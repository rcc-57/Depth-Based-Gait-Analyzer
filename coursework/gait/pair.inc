// lab.command authenticates once on the user's terminal. Run only the
// existing camera command with sudo, never the UI or a shell script.
static void configureCameraWorker(NSTask *task, NSArray<NSString *> *arguments)
{
    task.executableURL=[NSURL fileURLWithPath:@"/usr/bin/sudo"];
    task.arguments=[@[@"-n",@GAIT_CLI_PATH] arrayByAddingObjectsFromArray:arguments];
}

static NSString *cameraFailure(NSString *log)
{
    if ([log containsString:@"sudo:"])
        return @"Срок доступа истёк или доступ отклонён. Запустите lab.command --overground из Терминала заново.";
    if ([log containsString:@"Library not loaded"])
        return @"Не удалось загрузить библиотеку камеры. Проверьте путь в журнале запуска.";
    NSString *detail=[log stringByTrimmingCharactersInSet:NSCharacterSet.whitespaceAndNewlineCharacterSet];
    return detail.length ? [detail componentsSeparatedByCharactersInSet:NSCharacterSet.newlineCharacterSet].lastObject :
                           @"Не удалось получить запись. Проверьте журнал в папке серии.";
}

@interface PairPanel : NSObject
@property(strong) NSPanel *sheet;
@property(strong) NSTextField *title,*message,*cue,*note;
@property(strong) NSImageView *image;
@property(strong) NSButton *start,*cancel,*folder,*confirm;
@property(strong) NSProgressIndicator *bar;
@property(strong) NSURL *root,*session,*run;
@property(copy) NSString *code;
@property(strong) NSTimer *timer;
@property(strong) NSTask *task,*speech;
@property NSInteger completed;
@property double firstFrame,deadline;
@property BOOL clap,walk,stopping;
@end

@implementation PairPanel
- (void)open:(NSWindow *)window root:(NSURL *)root code:(NSString *)code
{
    self.code=code;
    self.root=root;
    self.sheet=[[NSPanel alloc] initWithContentRect:NSMakeRect(0,0,668,570)
        styleMask:NSWindowStyleMaskTitled backing:NSBackingStoreBuffered defer:NO];
    self.sheet.title=@"Контрольная серия";
    self.sheet.contentView.wantsLayer=YES;
    self.sheet.contentView.layer.backgroundColor=NSColor.windowBackgroundColor.CGColor;
    self.title=label(@"Два прохода по полу",24,NSFontWeightSemibold);
    self.note=label([NSString stringWithFormat:@"%@   •   D455F   •   2 записи по 12 секунд",code],13);
    self.note.textColor=NSColor.secondaryLabelColor;
    self.bar=[NSProgressIndicator new];
    self.bar.indeterminate=NO;
    self.bar.minValue=0;
    self.bar.maxValue=2;
    self.image=[NSImageView new];
    self.image.imageScaling=NSImageScaleProportionallyUpOrDown;
    self.image.wantsLayer=YES;
    self.image.layer.backgroundColor=[NSColor colorWithWhite:.10 alpha:1].CGColor;
    self.image.layer.cornerRadius=10;
    self.image.layer.masksToBounds=YES;
    self.cue=label(@"",20,NSFontWeightSemibold);
    self.message=[NSTextField wrappingLabelWithString:@""];
    self.message.font=[NSFont systemFontOfSize:14];
    self.confirm=[NSButton checkboxWithTitle:@"Камера и метки A, B, C на прежних местах. Телефон уже снимает."
        target:self action:@selector(checked:)];
    self.start=[NSButton buttonWithTitle:@"Начать первый проход" target:self action:@selector(begin:)];
    self.start.contentTintColor=NSColor.controlAccentColor;
    self.cancel=[NSButton buttonWithTitle:@"Закрыть" target:self action:@selector(cancel:)];
    self.folder=[NSButton buttonWithTitle:@"Показать файлы" target:self action:@selector(reveal:)];
    self.folder.enabled=NO;
    NSStackView *buttons=stack(@[self.start,self.cancel,self.folder],NSUserInterfaceLayoutOrientationHorizontal,10);
    NSStackView *body=stack(@[self.title,self.note,self.bar,self.image,self.cue,self.message,
                             self.confirm,buttons],NSUserInterfaceLayoutOrientationVertical,10);
    [self.sheet.contentView addSubview:body];
    for (NSView *v in @[self.bar,self.image,self.message])
        [v.widthAnchor constraintEqualToConstant:612].active=YES;
    [self.image.heightAnchor constraintEqualToConstant:222].active=YES;
    [self.message.heightAnchor constraintEqualToConstant:60].active=YES;
    [body.leadingAnchor constraintEqualToAnchor:self.sheet.contentView.leadingAnchor constant:28].active=YES;
    [body.topAnchor constraintEqualToAnchor:self.sheet.contentView.topAnchor constant:20].active=YES;
    [self prepare];
    [window beginSheet:self.sheet completionHandler:nil];
}

- (void)prepare
{
    self.cue.stringValue=self.completed ? @"Второй проход  ·  включите новый ролик" : @"Первый проход  ·  подготовка";
    self.message.stringValue=self.completed ?
        @"Первая запись сохранена. Остановите видео телефона и включите следующее. Вернитесь за A. После хлопка дождитесь команды «Идите»." :
        @"Поставьте телефон сбоку. Выберите 60 кадр/с, в кадре должны быть видны руки и обе стопы. После нажатия «Начать» у вас будет 10 секунд, чтобы встать за A.";
    self.confirm.enabled=YES;
    self.confirm.state=NSControlStateValueOff;
    self.start.enabled=NO;
    self.start.title=self.completed ? @"Начать второй проход" : @"Начать первый проход";
    self.image.image=[NSImage imageWithSystemSymbolName:@"figure.walk" accessibilityDescription:@"Ожидание прохода"];
    self.image.contentTintColor=NSColor.whiteColor;
    self.cancel.title=@"Закрыть";
    self.cancel.enabled=YES;
    self.bar.doubleValue=self.completed;
}

- (void)checked:(id)sender
{
    (void)sender;
    self.start.enabled=!self.timer && !self.task && self.completed<2 && self.confirm.state==NSControlStateValueOn;
}

- (void)say:(NSString *)text
{
    if (self.speech.running) [self.speech terminate];
    self.speech=[NSTask new];
    self.speech.executableURL=[NSURL fileURLWithPath:@"/usr/bin/say"];
    self.speech.arguments=@[@"-v",@"Milena",@"-r",@"185",text];
    if (![self.speech launchAndReturnError:nil]) NSBeep();
}

- (void)begin:(id)sender
{
    (void)sender;
    if (self.task || self.timer || !self.start.enabled || self.completed>=2) return;
    self.start.enabled=self.confirm.enabled=self.folder.enabled=NO;
    self.cancel.title=@"Отменить";
    self.stopping=NO;
    self.deadline=NSProcessInfo.processInfo.systemUptime+10;
    self.message.stringValue=@"На «Хлопок» один раз хлопните перед собой. На «Идите» пройдите прямо за B.";
    self.timer=[NSTimer scheduledTimerWithTimeInterval:.1 target:self selector:@selector(tick:) userInfo:nil repeats:YES];
    [self tick:self.timer];
}

- (void)resetWithError:(NSString *)message
{
    [self.timer invalidate];
    self.timer=nil;
    [self prepare];
    self.folder.enabled=self.run && [NSFileManager.defaultManager fileExistsAtPath:self.run.path];
    self.cue.stringValue=@"Не удалось выполнить запись";
    self.message.stringValue=message;
}

- (void)recordPass
{
    if (!self.run)
        self.run=[self.root URLByAppendingPathComponent:[@"pair-" stringByAppendingString:NSUUID.UUID.UUIDString]];
    NSFileManager *fm=NSFileManager.defaultManager;
    NSError *err=nil;
    if (![fm createDirectoryAtURL:self.run withIntermediateDirectories:YES
                        attributes:@{NSFilePosixPermissions:@0700} error:&err])
    { [self resetWithError:err.localizedDescription]; return; }
    NSString *name=[NSString stringWithFormat:@"walk-%ld-%@-%@",(long)self.completed+1,self.code,NSUUID.UUID.UUIDString];
    self.session=[self.run URLByAppendingPathComponent:name];
    NSURL *logURL=[self.session URLByAppendingPathExtension:@"log"];
    if (![fm createFileAtPath:logURL.path contents:nil attributes:@{NSFilePosixPermissions:@0600}])
    { [self resetWithError:@"Не удалось создать журнал серии."]; return; }
    NSFileHandle *log=[NSFileHandle fileHandleForWritingToURL:logURL error:&err];
    if (!log) { [self resetWithError:err.localizedDescription]; return; }
    NSTask *worker=[NSTask new];
    configureCameraWorker(worker,@[@"record",self.session.path,self.code,@"12",@"--guided"]);
    worker.standardError=log;
    worker.standardOutput=log;
    __weak PairPanel *weak=self;
    worker.terminationHandler=^(NSTask *task) {
        [log closeFile];
        dispatch_async(dispatch_get_main_queue(),^{ [weak finish:task.terminationStatus]; });
    };
    if (![worker launchAndReturnError:&err])
    { [log closeFile]; [self resetWithError:err.localizedDescription]; return; }
    self.task=worker;
    self.firstFrame=0;
    self.clap=self.walk=self.stopping=NO;
    self.cancel.title=@"Остановить";
    self.cue.stringValue=@"Подключение D455F…";
}

- (void)tick:(NSTimer *)timer
{
    if (timer!=self.timer || self.stopping) return;
    if (!self.task)
    {
        const int remaining=(int)std::ceil(self.deadline-NSProcessInfo.processInfo.systemUptime);
        if (remaining>0)
            self.cue.stringValue=[NSString stringWithFormat:@"До записи %d с  ·  встаньте за A",remaining];
        else
            [self recordPass];
        return;
    }
    NSURL *url=[self.session URLByAppendingPathComponent:@"preview.jpg"];
    NSImage *frame=[[NSImage alloc] initWithContentsOfURL:url];
    if (!frame)
    {
        if (self.walk) self.cue.stringValue=@"Проверка и сохранение записи…";
        return;
    }
    self.image.contentTintColor=nil;
    self.image.image=frame;
    double now=NSProcessInfo.processInfo.systemUptime;
    if (!self.firstFrame) self.firstFrame=now;
    double t=now-self.firstFrame;
    self.bar.doubleValue=self.completed+std::min(t/12.,.99);
    if (!self.clap && t>=1) { self.clap=YES; [self say:@"Хлопок"]; }
    if (!self.walk && t>=4) { self.walk=YES; [self say:@"Идите"]; }
    self.cue.stringValue=self.walk ? @"Идите прямо за B" : (self.clap ? @"Хлопок  ·  ждите команды «Идите»" : @"Идёт запись  ·  стойте за A");
    self.message.stringValue=[NSString stringWithFormat:@"Проход %ld из 2   •   %.1f с\nПродолжайте запись телефона до сообщения о сохранении.",(long)self.completed+1,t];
}

- (void)finish:(int)status
{
    [self.timer invalidate];
    self.timer=nil;
    self.task=nil;
    NSFileManager *fm=NSFileManager.defaultManager;
    [fm removeItemAtURL:[self.session URLByAppendingPathExtension:@"stop"] error:nil];
    self.folder.enabled=YES;
    self.cancel.enabled=YES;
    self.cancel.title=@"Закрыть";
    NSDictionary *meta=readJSON([self.session URLByAppendingPathComponent:@"session.json"]);
    BOOL saved=[meta[@"status"] isEqual:@"complete"] &&
        [fm fileExistsAtPath:[self.session URLByAppendingPathComponent:@"recording.db3"].path];
    if (status || !saved || self.stopping || !self.walk)
    {
        BOOL stopped=self.stopping;
        [self prepare];
        self.cue.stringValue=stopped ? @"Проход остановлен" : @"Не удалось завершить проход";
        NSString *log=[NSString stringWithContentsOfURL:[self.session URLByAppendingPathExtension:@"log"]
                                                encoding:NSUTF8StringEncoding error:nil];
        self.message.stringValue=saved ? @"Файл сохранён, но команды или запись прерваны. Проверьте папку серии до повтора." :
            (stopped ? @"Остановите видео телефона. Следующая попытка сохранится отдельно." : cameraFailure(log));
        return;
    }
    ++self.completed;
    [self say:@"Сохранено. Остановите видео телефона."];
    if (self.completed<2) { [self prepare]; return; }
    self.bar.doubleValue=2;
    self.start.hidden=self.confirm.hidden=YES;
    self.cue.stringValue=@"Оба прохода сохранены";
    self.message.stringValue=@"Остановите видео. Сохраните два исходных ролика в порядке записи. Кнопка «Показать файлы» откроет папку с обеими записями RealSense.";
}

- (void)reveal:(id)sender
{
    (void)sender;
    if (self.run) [NSWorkspace.sharedWorkspace openURL:self.run];
}

- (void)cancel:(id)sender
{
    (void)sender;
    if (self.timer && !self.task)
    {
        [self.timer invalidate];
        self.timer=nil;
        self.folder.enabled=self.completed>0;
        [self prepare];
        self.cue.stringValue=@"Отсчёт отменён";
        return;
    }
    if (!self.task) { [self.sheet.sheetParent endSheet:self.sheet]; return; }
    if (![NSFileManager.defaultManager createFileAtPath:[self.session.path stringByAppendingPathExtension:@"stop"]
        contents:nil attributes:@{NSFilePosixPermissions:@0600}])
    { self.message.stringValue=@"Не удалось послать остановку. Дождитесь окончания записи."; return; }
    self.stopping=YES;
    self.cancel.enabled=NO;
    self.cue.stringValue=@"Остановка…";
    self.message.stringValue=@"Дождитесь остановки камеры.";
}
@end
