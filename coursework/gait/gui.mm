#import <AppKit/AppKit.h>
#import <UniformTypeIdentifiers/UniformTypeIdentifiers.h>
#import <QuartzCore/QuartzCore.h>

#include <algorithm>

#include <cmath>
#include <sys/stat.h>

@interface TrajectoryView : NSView
@property(copy) NSArray<NSDictionary *> *samples;
@property(copy) NSString *axis;
@end

@interface ActionButton : NSButton
@end

@implementation ActionButton
- (void)drawRect:(NSRect)dirty
{
    (void)dirty;
    NSRect rect = NSInsetRect(self.bounds,1,1);
    NSBezierPath *path = [NSBezierPath bezierPathWithRoundedRect:rect xRadius:6 yRadius:6];
    NSColor *fill = self.isHighlighted ? NSColor.selectedControlColor : NSColor.controlBackgroundColor;
    [fill setFill];
    [path fill];
    [NSColor.separatorColor setStroke];
    [path stroke];
    NSDictionary *style = @{NSFontAttributeName: [NSFont systemFontOfSize:13 weight:NSFontWeightMedium],
        NSForegroundColorAttributeName: self.enabled ? NSColor.labelColor : NSColor.disabledControlTextColor};
    NSSize size = [self.title sizeWithAttributes:style];
    [self.title drawAtPoint:NSMakePoint(NSMidX(rect)-size.width/2,NSMidY(rect)-size.height/2) withAttributes:style];
}
@end

@implementation TrajectoryView
- (void)drawRect:(NSRect)dirty
{
    [super drawRect:dirty];
    [[NSColor controlBackgroundColor] setFill];
    NSRectFill(self.bounds);
    if (self.samples.count < 2)
        return;

    const NSRect graph = NSMakeRect(43, 24, self.bounds.size.width - 54, self.bounds.size.height - 44);
    const double t0 = [self.samples.firstObject[@"s"] doubleValue], t1 = [self.samples.lastObject[@"s"] doubleValue];
    double low = INFINITY, high = -INFINITY;
    for (NSDictionary *row in self.samples)
        for (NSString *side in @[@"L",@"R"])
            if ([row[side] isKindOfClass:NSNumber.class])
            {
                const double value = [row[side] doubleValue];
                low = std::min(low, value);
                high = std::max(high, value);
            }
    if (!std::isfinite(low) || t1 <= t0)
        return;
    if (high - low < 0.01)
        high = low + 0.01;

    NSDictionary *caption = @{NSFontAttributeName: [NSFont monospacedDigitSystemFontOfSize:11 weight:NSFontWeightRegular],
                              NSForegroundColorAttributeName:NSColor.secondaryLabelColor};
    [self.axis drawAtPoint:NSMakePoint(10, NSMaxY(graph)+3) withAttributes:caption];
    [@"Левая" drawAtPoint:NSMakePoint(NSMaxX(graph)-82,NSMaxY(graph)+3)
            withAttributes:@{NSFontAttributeName:caption[NSFontAttributeName],NSForegroundColorAttributeName:NSColor.systemTealColor}];
    [@"Правая" drawAtPoint:NSMakePoint(NSMaxX(graph)-38,NSMaxY(graph)+3)
            withAttributes:@{NSFontAttributeName:caption[NSFontAttributeName],NSForegroundColorAttributeName:NSColor.systemOrangeColor}];
    [[NSString stringWithFormat:@"%.2f",high] drawAtPoint:NSMakePoint(6,NSMaxY(graph)-7) withAttributes:caption];
    [[NSString stringWithFormat:@"%.2f",low] drawAtPoint:NSMakePoint(6,NSMinY(graph)-6) withAttributes:caption];
    [[NSString stringWithFormat:@"%.2f с",t0] drawAtPoint:NSMakePoint(NSMinX(graph),5) withAttributes:caption];
    [[NSString stringWithFormat:@"%.2f с",t1] drawAtPoint:NSMakePoint(NSMaxX(graph)-44,5) withAttributes:caption];
    [NSColor.separatorColor setStroke];
    [NSBezierPath strokeRect:graph];

    NSArray<NSColor *> *colors = @[[NSColor systemTealColor], [NSColor systemOrangeColor]];
    for (NSInteger side = 0; side < 2; ++side)
    {
        NSString *key = side ? @"R" : @"L";
        NSBezierPath *path = [NSBezierPath bezierPath];
        double previous = -INFINITY;
        for (NSDictionary *sample in self.samples)
        {
            if (![sample[key] isKindOfClass:NSNumber.class])
            {
                previous = -INFINITY;
                continue;
            }
            const double time = [sample[@"s"] doubleValue];
            const NSPoint point = NSMakePoint(NSMinX(graph) + (time-t0)/(t1-t0)*NSWidth(graph),
                NSMinY(graph) + ([sample[key] doubleValue]-low)/(high-low)*NSHeight(graph));
            if (time-previous > 0.12)
                [path moveToPoint:point];
            else
                [path lineToPoint:point];
            previous = time;
        }
        [colors[side] setStroke];
        path.lineWidth = 1.8;
        [path stroke];
    }
}
@end

static NSTextField *label(NSString *text, CGFloat size, NSFontWeight weight = NSFontWeightRegular)
{
    NSTextField *view = [NSTextField labelWithString:text];
    view.font = [NSFont systemFontOfSize:size weight:weight];
    view.selectable = YES;
    return view;
}

static NSStackView *stack(NSArray<NSView *> *children, NSUserInterfaceLayoutOrientation axis, CGFloat spacing)
{
    NSStackView *view = [NSStackView stackViewWithViews:children];
    view.translatesAutoresizingMaskIntoConstraints = NO;
    view.orientation = axis;
    view.spacing = spacing;
    view.alignment = axis == NSUserInterfaceLayoutOrientationVertical ? NSLayoutAttributeLeading : NSLayoutAttributeCenterY;
    return view;
}

static NSURL *chooseFile(NSArray<NSString *> *extensions)
{
    NSOpenPanel *panel = [NSOpenPanel openPanel];
    NSMutableArray<UTType *> *types = [NSMutableArray array];
    for (NSString *extension in extensions)
        if (UTType *type = [UTType typeWithFilenameExtension:extension])
            [types addObject:type];
    panel.allowedContentTypes = types;
    panel.canChooseDirectories = NO;
    return [panel runModal] == NSModalResponseOK ? panel.URL : nil;
}

@interface GaitApp : NSObject <NSApplicationDelegate>
@property(strong) NSWindow *window;
@property(strong) NSTextField *sourceLabel, *statusLabel, *qualityLabel, *metricLabel, *frameLabel;
@property(strong) NSTextField *participant, *seconds, *startTime, *endTime;
@property(strong) NSButton *previewButton, *startButton, *stopButton, *openButton, *processButton, *floorButton, *manualButton, *reportButton;
@property(strong) NSProgressIndicator *progress;
@property(strong) NSImageView *image;
@property(strong) TrajectoryView *trajectory;
@property(strong) NSSlider *slider;
@property(strong) NSURL *recording, *floor, *manual, *activeSession, *resultDirectory;
@property(strong) NSDictionary *result;
@property(strong) NSTask *task;
@property(strong) NSTimer *previewTimer;
@property BOOL recordingActive;
@property BOOL snapshotRequested;
@end

@implementation GaitApp

- (NSButton *)button:(NSString *)title action:(SEL)action
{
    ActionButton *button = [[ActionButton alloc] initWithFrame:NSZeroRect];
    button.title = title;
    button.target = self;
    button.action = action;
    button.bezelStyle = NSBezelStylePush;
    return button;
}

- (NSTextField *)field:(NSString *)value hint:(NSString *)hint width:(CGFloat)width
{
    NSTextField *field = [NSTextField textFieldWithString:value];
    field.placeholderString = hint;
    [field setAccessibilityLabel:hint];
    [field.widthAnchor constraintEqualToConstant:width].active = YES;
    return field;
}

- (void)applicationDidFinishLaunching:(NSNotification *)notification
{
    (void)notification;
    self.window = [[NSWindow alloc] initWithContentRect:NSMakeRect(0,0,1100,750)
        styleMask:NSWindowStyleMaskTitled | NSWindowStyleMaskClosable | NSWindowStyleMaskMiniaturizable |
                  NSWindowStyleMaskResizable backing:NSBackingStoreBuffered defer:NO];
    self.window.title = @"Оценка походки";
    self.window.minSize = NSMakeSize(900,690);
    [self.window center];

    self.participant = [self field:@"P001" hint:@"Код участника" width:101];
    self.seconds = [self field:@"10" hint:@"Длительность записи, с" width:54];
    self.startTime = [self field:@"" hint:@"Начало, с" width:103];
    self.endTime = [self field:@"" hint:@"Конец, с" width:103];
    self.previewButton = [self button:@"Проверить камеру" action:@selector(startPreview:)];
    self.startButton = [self button:@"Начать запись" action:@selector(startRecording:)];
    self.stopButton = [self button:@"Остановить" action:@selector(stopRecording:)];
    self.openButton = [self button:@"Открыть запись…" action:@selector(openRecording:)];
    self.floorButton = [self button:@"Плоскость пола…" action:@selector(openFloor:)];
    self.manualButton = [self button:@"Ручная разметка…" action:@selector(openManual:)];
    self.processButton = [self button:@"Обработать" action:@selector(process:)];
    self.reportButton = [self button:@"Открыть результат…" action:@selector(openResult:)];
    self.progress = [[NSProgressIndicator alloc] initWithFrame:NSMakeRect(0,0,16,16)];
    self.progress.style = NSProgressIndicatorStyleSpinning;
    self.progress.controlSize = NSControlSizeSmall;
    self.progress.displayedWhenStopped = NO;
    [self.progress.widthAnchor constraintEqualToConstant:18].active = YES;

    self.sourceLabel = [NSTextField wrappingLabelWithString:@"Выберите запись RealSense или запустите камеру."];
    self.sourceLabel.selectable = YES;
    self.statusLabel = [NSTextField wrappingLabelWithString:@"Ожидание записи"];
    self.statusLabel.selectable = YES;
    self.qualityLabel = [NSTextField wrappingLabelWithString:@"Пары RGB-D и качество позы появятся после обработки."];
    self.qualityLabel.selectable = YES;
    self.metricLabel = label(@"Показатели ещё не рассчитаны",13);
    self.metricLabel.maximumNumberOfLines = 12;
    self.metricLabel.lineBreakMode = NSLineBreakByWordWrapping;
    auto heading = label(@"Оценка походки",31,NSFontWeightSemibold);

    NSStackView *controls = stack(@[
        label(@"Регистрация",17,NSFontWeightSemibold),
        stack(@[self.participant, self.seconds, label(@"с",13)],NSUserInterfaceLayoutOrientationHorizontal,6),
        self.previewButton,
        stack(@[self.startButton,self.stopButton],NSUserInterfaceLayoutOrientationHorizontal,5),
        label(@"Запись и обработка",17,NSFontWeightSemibold), self.openButton,self.sourceLabel,
        stack(@[self.startTime,self.endTime],NSUserInterfaceLayoutOrientationHorizontal,6),
        self.floorButton,self.manualButton,self.processButton,self.reportButton,
        label(@"Результаты",17,NSFontWeightSemibold),self.qualityLabel,self.metricLabel
    ],NSUserInterfaceLayoutOrientationVertical,10);
    [controls.widthAnchor constraintEqualToConstant:306].active = YES;
    for (NSTextField *field in @[self.sourceLabel,self.qualityLabel,self.metricLabel])
        [field.widthAnchor constraintEqualToAnchor:controls.widthAnchor].active = YES;

    self.image = [[NSImageView alloc] init];
    self.image.imageScaling = NSImageScaleProportionallyUpOrDown;
    self.image.imageAlignment = NSImageAlignCenter;
    self.image.wantsLayer = YES;
    self.image.layer.backgroundColor = NSColor.controlBackgroundColor.CGColor;
    self.image.layer.cornerRadius = 9;
    [self.image setAccessibilityLabel:@"Предпросмотр RGB"];
    self.frameLabel = label(@"Предпросмотр RGB",13,NSFontWeightMedium);
    self.slider = [NSSlider sliderWithValue:0 minValue:0 maxValue:1 target:self action:@selector(changeFrame:)];
    [self.slider setAccessibilityLabel:@"Кадр записи"];
    self.trajectory = [[TrajectoryView alloc] init];
    NSStackView *viewer = stack(@[self.frameLabel,self.image,self.slider,self.trajectory],
                                NSUserInterfaceLayoutOrientationVertical,8);
    for (NSView *view in @[self.image,self.slider,self.trajectory])
        [view.widthAnchor constraintEqualToAnchor:viewer.widthAnchor].active = YES;
    [self.image.heightAnchor constraintGreaterThanOrEqualToConstant:260].active = YES;
    [self.trajectory.heightAnchor constraintEqualToConstant:128].active = YES;

    NSView *root = self.window.contentView;
    root.wantsLayer = YES;
    root.layer.backgroundColor = NSColor.windowBackgroundColor.CGColor;
    NSStackView *status = stack(@[self.progress,self.statusLabel],NSUserInterfaceLayoutOrientationHorizontal,5);
    NSStackView *header = stack(@[heading,status],NSUserInterfaceLayoutOrientationVertical,5);
    for (NSView *view in @[header,controls,viewer])
        [root addSubview:view];
    [NSLayoutConstraint activateConstraints:@[
        [header.leadingAnchor constraintEqualToAnchor:root.leadingAnchor constant:24],
        [header.trailingAnchor constraintLessThanOrEqualToAnchor:root.trailingAnchor constant:-24],
        [header.topAnchor constraintEqualToAnchor:root.topAnchor constant:18],
        [self.statusLabel.widthAnchor constraintLessThanOrEqualToAnchor:root.widthAnchor multiplier:0.91],
        [controls.leadingAnchor constraintEqualToAnchor:header.leadingAnchor],
        [controls.topAnchor constraintEqualToAnchor:header.bottomAnchor constant:18],
        [controls.bottomAnchor constraintLessThanOrEqualToAnchor:root.bottomAnchor constant:-12],
        [viewer.leadingAnchor constraintEqualToAnchor:controls.trailingAnchor constant:24],
        [viewer.trailingAnchor constraintEqualToAnchor:root.trailingAnchor constant:-24],
        [viewer.topAnchor constraintEqualToAnchor:controls.topAnchor],
        [viewer.bottomAnchor constraintEqualToAnchor:root.bottomAnchor constant:-17]
    ]];

    NSMenu *main = [[NSMenu alloc] init];
    NSMenuItem *app = [[NSMenuItem alloc] init];
    [main addItem:app];
    app.submenu = [[NSMenu alloc] initWithTitle:@"Оценка походки"];
    [app.submenu addItemWithTitle:@"Завершить работу" action:@selector(terminate:) keyEquivalent:@"q"];
    NSApp.mainMenu = main;
    [self updateControls];
    [self.window makeKeyAndOrderFront:nil];
    [NSApp activate];
    NSArray<NSString *> *arguments = NSProcessInfo.processInfo.arguments;
    self.snapshotRequested = arguments.count == 4 && [arguments[3] isEqualToString:@"--snapshot"];
    if (arguments.count >= 3 && [arguments[1] isEqualToString:@"--show-result"])
        [self showResult:[NSURL fileURLWithPath:arguments[2]]];
    if (arguments.count >= 3 && [arguments[1] isEqualToString:@"--process-recording"])
    {
        [self selectRecording:[NSURL fileURLWithPath:arguments[2]]];
        [self process:nil];
    }
}

- (BOOL)applicationShouldTerminateAfterLastWindowClosed:(NSApplication *)sender
{
    (void)sender;
    return YES;
}

- (NSApplicationTerminateReply)applicationShouldTerminate:(NSApplication *)sender
{
    (void)sender;
    if (!self.task.running)
        return NSTerminateNow;
    [self setStatus:@"Дождитесь окончания операции или остановите запись." error:NO];
    return NSTerminateCancel;
}

- (void)setStatus:(NSString *)text error:(BOOL)error
{
    self.statusLabel.stringValue = text;
    self.statusLabel.textColor = error ? NSColor.systemRedColor : NSColor.secondaryLabelColor;
}

- (void)updateControls
{
    BOOL idle = self.task == nil;
    self.startButton.enabled = idle;
    self.previewButton.enabled = idle;
    self.stopButton.enabled = !idle && self.recordingActive;
    self.openButton.enabled = idle;
    self.floorButton.enabled = idle;
    self.manualButton.enabled = idle;
    self.reportButton.enabled = idle;
    self.processButton.enabled = idle && self.recording != nil;
    self.slider.enabled = self.result[@"overlays"] && [self.result[@"overlays"] count] > 1;
    for (NSTextField *field in @[self.participant,self.seconds,self.startTime,self.endTime])
        field.enabled = idle;
}

- (NSURL *)sessionRoot
{
    NSString *override = NSProcessInfo.processInfo.environment[@"GAIT_SESSION_ROOT"];
    NSURL *root = override.length ? [NSURL fileURLWithPath:override isDirectory:YES] :
        [[NSFileManager.defaultManager URLsForDirectory:NSApplicationSupportDirectory inDomains:NSUserDomainMask].firstObject
         URLByAppendingPathComponent:@"GaitCoursework/Sessions" isDirectory:YES];
    NSError *error;
    if (![NSFileManager.defaultManager createDirectoryAtURL:root withIntermediateDirectories:YES
                                                attributes:@{NSFilePosixPermissions:@0700} error:&error])
    {
        [self setStatus:error.localizedDescription error:YES];
        return nil;
    }
    return root;
}

- (NSString *)code
{
    NSString *code = self.participant.stringValue.uppercaseString;
    NSCharacterSet *valid = [NSCharacterSet characterSetWithCharactersInString:@"ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-_"];
    if (!code.length || code.length > 32 || [code rangeOfCharacterFromSet:valid.invertedSet].location != NSNotFound)
    {
        [self setStatus:@"Укажите код участника из букв A–Z, цифр, дефиса или подчёркивания." error:YES];
        return nil;
    }
    return code;
}

- (void)clearResult
{
    self.result = nil;
    self.resultDirectory = nil;
    self.image.image = nil;
    self.trajectory.samples = @[];
    [self.trajectory setNeedsDisplay:YES];
    self.frameLabel.stringValue = @"Предпросмотр RGB";
    self.qualityLabel.stringValue = @"Ожидание обработки";
    self.metricLabel.stringValue = @"Показатели ещё не рассчитаны";
    self.slider.doubleValue = 0;
}

- (void)selectRecording:(NSURL *)url
{
    if (!url || self.task)
        return;
    self.recording = url;
    self.floor = nil;
    self.manual = nil;
    self.startTime.stringValue = @"";
    self.endTime.stringValue = @"";
    self.floorButton.title = @"Плоскость пола…";
    self.manualButton.title = @"Ручная разметка…";
    [self clearResult];
    self.sourceLabel.stringValue = url.lastPathComponent;
    [self setStatus:@"Запись выбрана" error:NO];
    [self updateControls];
}

- (void)application:(NSApplication *)sender openFiles:(NSArray<NSString *> *)names
{
    if (!self.task && names.count)
    {
        NSURL *url = [NSURL fileURLWithPath:names.firstObject];
        if ([url.pathExtension isEqual:@"json"] && self.window)
            [self showResult:url];
        else
            [self selectRecording:url];
    }
    [sender replyToOpenOrPrint:NSApplicationDelegateReplySuccess];
}

- (IBAction)openRecording:(id)sender { (void)sender; [self selectRecording:chooseFile(@[@"db3",@"bag"])]; }

- (IBAction)openFloor:(id)sender
{
    (void)sender;
    if (NSURL *url = chooseFile(@[@"txt"]))
    {
        self.floor = url;
        self.floorButton.title = @"Плоскость пола выбрана";
        [self setStatus:url.lastPathComponent error:NO];
    }
}

- (IBAction)openManual:(id)sender
{
    (void)sender;
    if (NSURL *url = chooseFile(@[@"csv"]))
    {
        self.manual = url;
        self.manualButton.title = @"Разметка выбрана";
        [self setStatus:url.lastPathComponent error:NO];
    }
}

- (IBAction)startRecording:(id)sender
{
    (void)sender;
    NSURL *root = [self sessionRoot];
    NSString *code = [self code];
    if (!root || !code)
        return;
    const double seconds = self.seconds.doubleValue;
    if (seconds < 1 || seconds > 120)
    {
        [self setStatus:@"Допустимая длительность записи от 1 до 120 с." error:YES];
        return;
    }
    NSURL *session = [root URLByAppendingPathComponent:[NSString stringWithFormat:@"%@-%@",code,NSUUID.UUID.UUIDString]];
    [self clearResult];
    [self launch:@[@"record",session.path,code,[NSString stringWithFormat:@"%.3f",seconds]] at:session recording:YES];
}

- (IBAction)startPreview:(id)sender
{
    (void)sender;
    NSURL *root = [self sessionRoot];
    NSString *code = [self code];
    if (!root || !code)
        return;
    NSURL *session = [root URLByAppendingPathComponent:[NSUUID.UUID.UUIDString stringByAppendingString:@"-preview"]];
    [self clearResult];
    [self launch:@[@"preview",session.path,code,@"15"] at:session recording:NO];
}

- (IBAction)stopRecording:(id)sender
{
    (void)sender;
    if (self.recordingActive && self.task.running)
    {
        [self.task interrupt];
        self.stopButton.enabled = NO;
        [self setStatus:@"Остановка камеры…" error:NO];
    }
}

- (IBAction)process:(id)sender
{
    (void)sender;
    if (!self.recording || self.task)
        return;
    NSURL *root = [self sessionRoot];
    NSString *code = [self code];
    if (!root || !code)
        return;
    NSURL *output = [root URLByAppendingPathComponent:[NSString stringWithFormat:@"%@-%@-analysis",code,NSUUID.UUID.UUIDString]];
    NSMutableArray *arguments = [NSMutableArray arrayWithArray:@[@"analyze",self.recording.path,output.path,@"--participant",code]];
    NSString *start = self.startTime.stringValue, *end = self.endTime.stringValue;
    if (start.length || end.length)
    {
        if (!start.length || !end.length || self.startTime.doubleValue >= self.endTime.doubleValue)
        {
            [self setStatus:@"Укажите начало и конец прямолинейного прохода в секундах." error:YES];
            return;
        }
        [arguments addObjectsFromArray:@[@"--start",[start stringByReplacingOccurrencesOfString:@"," withString:@"."],
                                         @"--end",[end stringByReplacingOccurrencesOfString:@"," withString:@"."]]];
    }
    if (self.floor)
        [arguments addObjectsFromArray:@[@"--floor",self.floor.path]];
    if (self.manual)
        [arguments addObjectsFromArray:@[@"--manual",self.manual.path]];
    [self launch:arguments at:output recording:NO];
}

- (void)launch:(NSArray<NSString *> *)arguments at:(NSURL *)output recording:(BOOL)recording
{
    const BOOL previewOnly = [arguments.firstObject isEqualToString:@"preview"];
    NSTask *task = [[NSTask alloc] init];
    task.executableURL = [NSURL fileURLWithPath:@GAIT_CLI_PATH];
    task.arguments = arguments;
    const auto logURL = [output.URLByDeletingLastPathComponent URLByAppendingPathComponent:
        [output.lastPathComponent stringByAppendingPathExtension:@"log"]];
    if (![NSFileManager.defaultManager createFileAtPath:logURL.path contents:nil
                                             attributes:@{NSFilePosixPermissions:@0600}])
    {
        [self setStatus:@"Не удалось создать журнал сеанса." error:YES];
        return;
    }
    auto log = [NSFileHandle fileHandleForWritingToURL:logURL error:nil];
    if (!log)
    {
        [self setStatus:@"Не удалось открыть журнал сеанса." error:YES];
        return;
    }
    task.standardOutput = log;
    task.standardError = log;
    __weak GaitApp *weakSelf = self;
    task.terminationHandler = ^(NSTask *finished) {
        [log closeFile];
        dispatch_async(dispatch_get_main_queue(), ^{
            GaitApp *strongSelf = weakSelf;
            if (!strongSelf)
                return;
            [strongSelf.previewTimer invalidate];
            strongSelf.previewTimer = nil;
            strongSelf.task = nil;
            strongSelf.recordingActive = NO;
            [strongSelf.progress stopAnimation:nil];
            if (finished.terminationStatus != 0)
            {
                NSString *message = [NSString stringWithContentsOfURL:logURL encoding:NSUTF8StringEncoding error:nil];
                NSString *line = [message stringByTrimmingCharactersInSet:NSCharacterSet.whitespaceAndNewlineCharacterSet];
                line = [line componentsSeparatedByCharactersInSet:NSCharacterSet.newlineCharacterSet].lastObject;
                if (!line.length)
                    line = @"Нет подробностей";
                [strongSelf setStatus:[NSString stringWithFormat:@"%@  Журнал %@",line,logURL.lastPathComponent] error:YES];
            }
            else if (recording)
            {
                [strongSelf selectRecording:[output URLByAppendingPathComponent:@"recording.db3"]];
                [strongSelf setStatus:@"Оба потока записаны. Можно начать обработку." error:NO];
            }
            else if (previewOnly)
                [strongSelf setStatus:@"Предпросмотр завершён" error:NO];
            else
                [strongSelf showResult:[output URLByAppendingPathComponent:@"result.json"]];
            [strongSelf updateControls];
        });
    };
    NSError *error;
    if (![task launchAndReturnError:&error])
    {
        [log closeFile];
        [self setStatus:error.localizedDescription error:YES];
        return;
    }
    self.task = task;
    self.activeSession = output;
    self.recordingActive = recording || previewOnly;
    if (self.recordingActive)
        self.previewTimer = [NSTimer scheduledTimerWithTimeInterval:0.3 target:self selector:@selector(refreshPreview:)
                                                         userInfo:nil repeats:YES];
    [self.progress startAnimation:nil];
    [self setStatus:self.recordingActive ? @"Подключение D455f…" : @"Декодирование записи и оценка позы…" error:NO];
    [self updateControls];
}

- (void)refreshPreview:(NSTimer *)timer
{
    (void)timer;
    NSURL *url = [self.activeSession URLByAppendingPathComponent:@"preview.jpg"];
    if (NSImage *image = [[NSImage alloc] initWithContentsOfURL:url])
    {
        self.image.image = image;
        self.frameLabel.stringValue = @"Предпросмотр D455f";
    }
}

- (IBAction)openResult:(id)sender
{
    (void)sender;
    if (NSURL *url = chooseFile(@[@"json"]))
        [self showResult:url];
}

- (void)showResult:(NSURL *)url
{
    NSData *data = [NSData dataWithContentsOfURL:url];
    id payload = data ? [NSJSONSerialization JSONObjectWithData:data options:0 error:nil] : nil;
    if (![payload isKindOfClass:NSDictionary.class] || ![payload[@"metrics"] isKindOfClass:NSDictionary.class] ||
        ![payload[@"overlays"] isKindOfClass:NSArray.class] || ![payload[@"trajectory"] isKindOfClass:NSArray.class])
    {
        [self setStatus:@"Не удалось открыть результат обработки (result.json)." error:YES];
        return;
    }
    if ([payload[@"source"] isKindOfClass:NSString.class])
    {
        NSURL *source = [NSURL fileURLWithPath:payload[@"source"]];
        if (![source isEqual:self.recording])
            [self selectRecording:source];
        self.recording = source;
        self.sourceLabel.stringValue = source.lastPathComponent;
    }
    if ([payload[@"participant"] isKindOfClass:NSString.class])
        self.participant.stringValue = payload[@"participant"];
    self.result = payload;
    self.resultDirectory = url.URLByDeletingLastPathComponent;
    const NSInteger frames = [payload[@"overlays"] count];
    self.slider.maxValue = std::max<NSInteger>(1,frames-1);
    self.slider.doubleValue = 0;
    NSDictionary *quality = payload[@"quality"];
    self.qualityLabel.stringValue = [NSString stringWithFormat:@"RGB-D %@ из %@ (%.1f%%)\nКадры без позы %@  ·  несколько людей %@",
        payload[@"paired"],payload[@"expected_pairs"],[payload[@"usable_ratio"] doubleValue]*100,
        quality[@"frames_without_pose"],quality[@"frames_multiple_people"]];
    NSDictionary *m = payload[@"metrics"];
    NSArray *rows = @[@[@"Каденс", @"шаг/мин", @"cadence_steps_min"], @[@"Время шага", @"с",@"step_time_s"],
        @[@"Время цикла", @"с",@"stride_time_s"], @[@"Длина шага", @"м",@"step_length_m"],
        @[@"Длина цикла", @"м",@"stride_length_m"], @[@"Скорость", @"м/с",@"speed_m_s"],
        @[@"Асимметрия времени", @"%",@"time_asymmetry_pct"], @[@"Асимметрия длины", @"%",@"length_asymmetry_pct"]];
    NSMutableArray *lines = [NSMutableArray array];
    for (NSArray *row in rows)
    {
        id value = m[row[2]];
        NSString *formatted = [value isKindOfClass:NSNumber.class] ?
            [NSString stringWithFormat:@"%.2f %@",[value doubleValue],row[1]] : @"—";
        [lines addObject:[NSString stringWithFormat:@"%@   %@",row[0],formatted]];
    }
    self.metricLabel.stringValue = [lines componentsJoinedByString:@"\n"];
    self.trajectory.samples = payload[@"trajectory"];
    self.trajectory.axis = [payload[@"trajectory_axis"] isEqual:@"along"] ?
        @"Пятки · вдоль прохода, м" : @"Пятки · глубина RGB, м";
    [self.trajectory setNeedsDisplay:YES];
    [self changeFrame:nil];
    NSString *reason = [payload[@"reason"] isKindOfClass:NSString.class] ? payload[@"reason"] : @"";
    [self setStatus:reason.length ? reason : @"Расчёт завершён" error:NO];
    [self updateControls];
    if (self.snapshotRequested)
    {
        self.snapshotRequested = NO;
        dispatch_async(dispatch_get_main_queue(), ^{ [self saveSnapshot]; });
    }
}

- (void)saveSnapshot
{
    NSView *view = self.window.contentView;
    [view layoutSubtreeIfNeeded];
    [view displayIfNeeded];
    NSBitmapImageRep *bitmap = [view bitmapImageRepForCachingDisplayInRect:view.bounds];
    [view cacheDisplayInRect:view.bounds toBitmapImageRep:bitmap];
    NSData *image = [bitmap representationUsingType:NSBitmapImageFileTypePNG properties:@{}];
    NSURL *path = [self.resultDirectory URLByAppendingPathComponent:@"gui-offline.png"];
    NSError *error;
    if (!image || ![image writeToURL:path options:NSDataWritingAtomic error:&error])
    {
        [self setStatus:@"Не удалось сохранить снимок окна." error:YES];
        return;
    }
    NSLog(@"Снимок окна сохранён в %@",path.path);
}

- (IBAction)changeFrame:(id)sender
{
    (void)sender;
    NSArray *frames = self.result[@"overlays"];
    if (!frames.count)
        return;
    const NSUInteger index = std::min(frames.count-1,static_cast<NSUInteger>(std::llround(self.slider.doubleValue)));
    NSDictionary *frame = frames[index];
    NSString *relative = frame[@"path"];
    if (![relative hasPrefix:@"overlay/"] || [relative containsString:@".."])
        return;
    self.image.image = [[NSImage alloc] initWithContentsOfURL:[self.resultDirectory URLByAppendingPathComponent:relative]];
    NSMutableString *caption = [NSMutableString stringWithFormat:@"Кадр %@    %.3f с",frame[@"frame"],[frame[@"s"] doubleValue]];
    for (NSDictionary *contact in self.result[@"contacts"])
        if ([contact[@"frame"] isEqual:frame[@"frame"]])
            [caption appendString:[contact[@"side"] isEqual:@"L"] ? @"    ·    Левая стопа" : @"    ·    Правая стопа"];
    self.frameLabel.stringValue = caption;
}
@end

int main()
{
    umask(0077);
    @autoreleasepool
    {
        NSApplication *application = NSApplication.sharedApplication;
        [application setActivationPolicy:NSApplicationActivationPolicyRegular];
        GaitApp *delegate = [[GaitApp alloc] init];
        application.delegate = delegate;
        [application run];
    }
    return 0;
}
