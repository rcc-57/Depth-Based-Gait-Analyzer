#import <AppKit/AppKit.h>
#import <UniformTypeIdentifiers/UniformTypeIdentifiers.h>
#import <QuartzCore/QuartzCore.h>

#include <algorithm>

#include <cmath>
#include "inputs.hpp"
#include <sys/stat.h>

@interface TrajectoryView : NSView
@property(copy) NSArray<NSDictionary *> *samples;
@property(copy) NSString *axis;
@property(copy) NSArray *events;
@property double cursor;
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
    for (NSDictionary *event in self.events)
    {
        BOOL right=[event[@"side"] isEqual:@"R"];
        double x=NSMinX(graph)+([event[@"s"] doubleValue]-t0)/(t1-t0)*NSWidth(graph);
        auto dot=[NSBezierPath bezierPathWithOvalInRect:NSMakeRect(x-3,NSMaxY(graph)-(right?17:8),6,6)];
        [colors[right] set];
        if ([event[@"accepted"] boolValue]) [dot fill]; else [dot stroke];
    }
    double x=NSMinX(graph)+(self.cursor-t0)/(t1-t0)*NSWidth(graph);
    [NSColor.labelColor setStroke];
    [NSBezierPath strokeLineFromPoint:NSMakePoint(x,NSMinY(graph)) toPoint:NSMakePoint(x,NSMaxY(graph))];
}
@end

@interface BeltView : NSImageView
@property(strong) NSMutableArray<NSNumber *> *corners;
@property double rgbWidth,rgbHeight;
@end
@implementation BeltView
- (void)mouseDown:(NSEvent *)event
{
    if (!self.corners || !self.image) return;
    NSPoint pos=[self convertPoint:event.locationInWindow fromView:nil];
    double k=std::min(self.bounds.size.width/self.rgbWidth,self.bounds.size.height/self.rgbHeight);
    double x=(pos.x-NSMidX(self.bounds))/k+self.rgbWidth*.5;
    double y=(self.isFlipped?1:-1)*(pos.y-NSMidY(self.bounds))/k+self.rgbHeight*.5;
    if (x<0 || y<0 || x>=self.rgbWidth || y>=self.rgbHeight) return;
    if (self.corners.count==8) [self.corners removeAllObjects];
    [self.corners addObjectsFromArray:@[@(x),@(y)]];
    [self setNeedsDisplay:YES];
}
- (void)drawRect:(NSRect)dirty
{
    [super drawRect:dirty];
    if (!self.corners.count) return;
    double k=std::min(self.bounds.size.width/self.rgbWidth,self.bounds.size.height/self.rgbHeight);
    auto path=[NSBezierPath bezierPath];
    [NSColor.systemYellowColor set];
    for (NSUInteger i=0;i<self.corners.count;i+=2)
    {
        NSPoint p=NSMakePoint(NSMidX(self.bounds)+k*(self.corners[i].doubleValue-self.rgbWidth*.5),
            NSMidY(self.bounds)+(self.isFlipped?1:-1)*k*(self.corners[i+1].doubleValue-self.rgbHeight*.5));
        if (i) [path lineToPoint:p]; else [path moveToPoint:p];
        [[@(i/2+1) stringValue] drawAtPoint:p withAttributes:@{NSForegroundColorAttributeName:NSColor.whiteColor,
            NSBackgroundColorAttributeName:NSColor.blackColor}];
    }
    if (self.corners.count==8) [path closePath];
    [path stroke];
}
@end

static NSDictionary *readJSON(NSURL *url)
{
    NSData *data=[NSData dataWithContentsOfURL:url];
    return data?[NSJSONSerialization JSONObjectWithData:data options:0 error:nil]:nil;
}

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

@interface FlippedClip : NSClipView
@end
@implementation FlippedClip
- (BOOL)isFlipped { return YES; }
@end

@interface GaitApp : NSObject <NSApplicationDelegate, NSWindowDelegate>
@property(strong) NSWindow *window;
@property(strong) NSTextField *sourceLabel, *statusLabel, *qualityLabel, *metricLabel, *frameLabel;
@property(strong) NSTextField *participant, *seconds, *startTime, *endTime;
@property(strong) NSButton *previewButton, *startButton, *stopButton, *openButton, *processButton, *floorButton, *manualButton, *reportButton;
@property(strong) NSProgressIndicator *progress;
@property(strong) BeltView *image;
@property(strong) NSTextField *belt;
@property(strong) NSButton *steady,*fit,*reviewButton;
@property(strong) NSStackView *manualBar;
@property(strong) NSMutableDictionary *labels;
@property(strong) NSURL *calSource,*reviewDir;
@property(strong) NSDictionary *review;
@property BOOL verify,autoProcess,blind,offline;
@property double extent;
@property(copy) NSString *suggestedStart,*suggestedEnd;
@property(strong) TrajectoryView *trajectory;
@property(strong) NSSlider *slider;
@property(strong) NSURL *recording, *floor, *manual, *activeSession, *resultDirectory;
@property(strong) NSDictionary *result;
@property(strong) NSTask *task;
@property(strong) NSTimer *previewTimer;
@property BOOL recordingActive;
@property BOOL labMode, treadmill, previewOnly, floorCapture, walkingCue, stopping;
@property(strong) NSButton *floorCaptureButton;
@property(strong) NSTimer *countdown;
@property(strong) NSTask *voice;
@property NSTimeInterval firstPairTime, countdownEnd;
@property NSInteger lastCount;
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
    NSArray<NSString *> *arguments = NSProcessInfo.processInfo.arguments;
    self.offline=[arguments containsObject:@"--offline-treadmill"];
    self.treadmill = self.offline || [arguments containsObject:@"--treadmill"];
    self.verify=[arguments containsObject:@"--verify"];
    self.labMode = self.treadmill || [arguments containsObject:@"--lab"];
    self.window = [[NSWindow alloc] initWithContentRect:NSMakeRect(0,0,1100,750)
        styleMask:NSWindowStyleMaskTitled | NSWindowStyleMaskClosable | NSWindowStyleMaskMiniaturizable |
                  NSWindowStyleMaskResizable backing:NSBackingStoreBuffered defer:NO];
    self.window.title = self.treadmill ? @"Оценка походки · Тредмил" : @"Оценка походки";
    self.window.delegate = self;
    self.window.minSize = NSMakeSize(900,690);
    [self.window center];

    self.participant = [self field:@"P001" hint:@"Код участника" width:101];
    self.seconds = [self field:@"10" hint:@"Длительность записи, с" width:54];
    self.startTime = [self field:@"" hint:@"Начало, с" width:103];
    self.endTime = [self field:@"" hint:@"Конец, с" width:103];
    self.previewButton = [self button:@"Предпросмотр" action:@selector(startPreview:)];
    self.floorCaptureButton = [self button:(self.treadmill ? @"Полотно · 5 с" : @"Снять пол · 5 с") action:@selector(recordFloor:)];
    self.startButton = [self button:(self.treadmill ? @"Записать ходьбу" : @"Записать проход") action:@selector(startRecording:)];
    self.stopButton = [self button:@"Остановить" action:@selector(stopRecording:)];
    self.openButton = [self button:@"Открыть запись…" action:@selector(openRecording:)];
    self.floorButton = [self button:(self.treadmill ? @"Плоскость полотна…" : @"Плоскость пола…") action:@selector(openFloor:)];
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
    self.metricLabel.maximumNumberOfLines = 0;
    self.metricLabel.preferredMaxLayoutWidth=330;
    self.qualityLabel.preferredMaxLayoutWidth=330;
    self.metricLabel.lineBreakMode = NSLineBreakByWordWrapping;
    auto heading = label(self.treadmill ? @"Ходьба на тредмиле" : @"Оценка походки",31,NSFontWeightSemibold);

    self.belt=[self field:@"" hint:@"Необязательно" width:99];
    [NSNotificationCenter.defaultCenter addObserver:self selector:@selector(boundsChanged:)
        name:NSControlTextDidChangeNotification object:self.startTime];
    [NSNotificationCenter.defaultCenter addObserver:self selector:@selector(boundsChanged:)
        name:NSControlTextDidChangeNotification object:self.endTime];
    self.steady=[NSButton checkboxWithTitle:@"Равномерность проверена" target:nil action:nil];
    self.fit=[self button:@"Создать из CAL…" action:@selector(chooseCal:)];
    self.reviewButton=[self button:@"Разметить RGB" action:@selector(blindReview:)];
    auto speedRow=stack(@[label(@"Скорость полотна, км/ч",13),self.belt],NSUserInterfaceLayoutOrientationHorizontal,6);
    auto calRow=stack(@[self.floorButton,self.fit],NSUserInterfaceLayoutOrientationHorizontal,4);
    NSStackView *controls = stack(@[
        label(@"Регистрация",17,NSFontWeightSemibold),
        stack(@[self.participant, self.seconds, label(@"с",13)],NSUserInterfaceLayoutOrientationHorizontal,6),
        stack(@[self.previewButton,self.floorCaptureButton],NSUserInterfaceLayoutOrientationHorizontal,5),
        stack(@[self.startButton,self.stopButton],NSUserInterfaceLayoutOrientationHorizontal,5),
        label(@"Запись и обработка",17,NSFontWeightSemibold), self.openButton,self.sourceLabel,
        stack(@[self.startTime,self.endTime],NSUserInterfaceLayoutOrientationHorizontal,6),
        speedRow,self.steady,calRow,
        stack(@[self.manualButton,self.reviewButton],NSUserInterfaceLayoutOrientationHorizontal,4),
        stack(@[self.processButton,self.reportButton],NSUserInterfaceLayoutOrientationHorizontal,4),
        label(@"Результаты",17,NSFontWeightSemibold),self.qualityLabel,self.metricLabel
    ],NSUserInterfaceLayoutOrientationVertical,7);
    speedRow.hidden=self.steady.hidden=self.fit.hidden=self.reviewButton.hidden=!self.treadmill;
    auto scroll=[[NSScrollView alloc] init];
    scroll.translatesAutoresizingMaskIntoConstraints=NO;
    scroll.hasVerticalScroller=YES;
    scroll.drawsBackground=NO;
    scroll.contentView=[[FlippedClip alloc] init];
    scroll.documentView=controls;
    [controls.topAnchor constraintEqualToAnchor:scroll.contentView.topAnchor].active=YES;
    [controls.leadingAnchor constraintEqualToAnchor:scroll.contentView.leadingAnchor].active=YES;
    [controls.widthAnchor constraintEqualToConstant:330].active = YES;
    [scroll.widthAnchor constraintEqualToConstant:350].active=YES;
    for (NSTextField *field in @[self.sourceLabel,self.qualityLabel,self.metricLabel])
        [field.widthAnchor constraintEqualToAnchor:controls.widthAnchor].active = YES;

    self.image = [[BeltView alloc] init];
    [self.image setContentCompressionResistancePriority:NSLayoutPriorityDefaultLow forOrientation:NSLayoutConstraintOrientationHorizontal];
    [self.image setContentCompressionResistancePriority:NSLayoutPriorityDefaultLow forOrientation:NSLayoutConstraintOrientationVertical];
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
    self.manualBar=stack(@[[self button:@"‹ Кадр" action:@selector(stepBack:)],
        [self button:@"Кадр ›" action:@selector(stepNext:)],[self button:@"Левая" action:@selector(tagLeft:)],
        [self button:@"Правая" action:@selector(tagRight:)],[self button:@"Снять" action:@selector(untag:)],
        [self button:@"Экспорт CSV" action:@selector(exportCSV:)]],NSUserInterfaceLayoutOrientationHorizontal,4);
    self.manualBar.hidden=YES;
    NSStackView *viewer = stack(@[self.frameLabel,self.image,self.slider,self.manualBar,self.trajectory],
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
    for (NSView *view in @[header,scroll,viewer])
        [root addSubview:view];
    [NSLayoutConstraint activateConstraints:@[
        [header.leadingAnchor constraintEqualToAnchor:root.leadingAnchor constant:24],
        [header.trailingAnchor constraintLessThanOrEqualToAnchor:root.trailingAnchor constant:-24],
        [header.topAnchor constraintEqualToAnchor:root.topAnchor constant:18],
        [self.statusLabel.widthAnchor constraintLessThanOrEqualToAnchor:root.widthAnchor multiplier:0.91],
        [scroll.leadingAnchor constraintEqualToAnchor:header.leadingAnchor],
        [scroll.topAnchor constraintEqualToAnchor:header.bottomAnchor constant:18],
        [scroll.bottomAnchor constraintEqualToAnchor:root.bottomAnchor constant:-12],
        [viewer.leadingAnchor constraintEqualToAnchor:scroll.trailingAnchor constant:24],
        [viewer.trailingAnchor constraintEqualToAnchor:root.trailingAnchor constant:-24],
        [viewer.topAnchor constraintEqualToAnchor:scroll.topAnchor],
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
    if (self.labMode && !self.offline)
        [self startPreview:nil];
    self.snapshotRequested = [arguments containsObject:@"--snapshot"];
    if (arguments.count >= 3 && [arguments[1] isEqualToString:@"--show-result"])
        [self showResult:[NSURL fileURLWithPath:arguments[2]]];
    if (arguments.count >= 3 && [arguments[1] isEqualToString:@"--process-recording"])
    {
        self.autoProcess=self.treadmill;
        [self selectRecording:[NSURL fileURLWithPath:arguments[2]]];
        if (!self.treadmill) [self process:nil];
    }
}

- (BOOL)windowShouldClose:(NSWindow *)sender
{
    (void)sender;
    if (self.task || self.countdown)
    {
        [self setStatus:@"Остановите съёмку или дождитесь завершения операции перед закрытием." error:NO];
        return NO;
    }
    return YES;
}

- (BOOL)applicationShouldTerminateAfterLastWindowClosed:(NSApplication *)sender
{
    (void)sender;
    return YES;
}

- (NSApplicationTerminateReply)applicationShouldTerminate:(NSApplication *)sender
{
    (void)sender;
    if (self.countdown || self.recordingActive)
    {
        [self stopRecording:nil];
        return self.task ? NSTerminateCancel : NSTerminateNow;
    }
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
    BOOL idle = !self.task && !self.countdown;
    self.belt.enabled=self.steady.enabled=idle;
    self.fit.enabled=idle;
    self.reviewButton.enabled=idle && self.recording && !self.image.corners;
    for (NSControl *b in self.manualBar.arrangedSubviews) b.enabled=idle;
    self.floorCaptureButton.enabled = idle;
    self.startButton.enabled = idle;
    self.previewButton.enabled = idle;
    self.stopButton.enabled = self.countdown || (self.recordingActive && !self.stopping);
    self.openButton.enabled = idle;
    self.floorButton.enabled = idle;
    self.manualButton.enabled = idle;
    self.reportButton.enabled = idle;
    self.processButton.enabled = idle && self.recording != nil && (!self.treadmill || (self.extent>0 && !self.image.corners));
    self.slider.enabled = idle && self.result[@"overlays"] && [self.result[@"overlays"] count] > 1;
    for (NSTextField *field in @[self.participant,self.seconds,self.startTime,self.endTime])
        field.enabled = idle;
}

- (NSURL *)sessionRoot
{
    NSString *override = NSProcessInfo.processInfo.environment[@"GAIT_SESSION_ROOT"];
    if (self.treadmill && !override.length) override=@GAIT_LAB_ROOT;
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
    self.blind=NO;
    self.manualBar.hidden=YES;
    self.trajectory.events=@[];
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

- (void)inspect:(NSURL *)url
{
    NSURL *out=[[self sessionRoot] URLByAppendingPathComponent:NSUUID.UUID.UUIDString];
    if (out) [self launch:@[@"inspect",url.path,out.path,@"--preview-step",self.calSource?@"30":@"1"] at:out recording:NO];
}

- (void)presentReview:(NSURL *)directory
{
    NSDictionary *info=readJSON([directory URLByAppendingPathComponent:@"review.json"]);
    if (!info) { [self setStatus:@"Проверка не удалась. Откройте запись заново" error:YES]; return; }
    if (self.calSource)
    {
        self.image.rgbWidth=[info[@"width"] doubleValue];
        self.image.rgbHeight=[info[@"height"] doubleValue];
        self.image.image=[[NSImage alloc] initWithContentsOfURL:[directory URLByAppendingPathComponent:
            info[@"overlays"][[info[@"overlays"] count]/2][@"path"]]];
        self.image.corners=[NSMutableArray array];
        self.fit.title=@"Рассчитать CAL";
        self.frameLabel.stringValue=@"Пустая лента · пятый щелчок начинает заново";
        [self setStatus:@"Щёлкните 4 угла внутри ленты по периметру. 1 → 2 вдоль движения человека, против хода ленты. Затем «Рассчитать CAL»." error:NO];
        return;
    }
    self.reviewDir=directory;
    self.review=info;
    self.extent=[info[@"extent"] doubleValue];
    self.startTime.stringValue=self.suggestedStart=[NSString stringWithFormat:@"%.3f",[info[@"start"] doubleValue]];
    self.endTime.stringValue=self.suggestedEnd=[NSString stringWithFormat:@"%.3f",[info[@"end"] doubleValue]];
    [self blindReview:nil];
    self.qualityLabel.stringValue=[NSString stringWithFormat:@"Файл %@/%@ пар · участок %@/%@\nПроверьте границы и равномерность.",info[@"paired"],info[@"expected"],info[@"selected"],info[@"target"]];
    if (self.autoProcess)
    {
        self.autoProcess=NO;
        NSArray *args=NSProcessInfo.processInfo.arguments;
        NSUInteger i=[args indexOfObject:@"--belt-kmh"];
        if (i!=NSNotFound && i+1<args.count) self.belt.stringValue=args[i+1];
        [self process:nil];
    }
}

- (IBAction)blindReview:(id)sender
{
    if (!self.review)
    {
        if (self.recording) [self selectRecording:self.recording];
        return;
    }
    [self clearResult];
    self.blind=YES;
    self.manualBar.hidden=NO;
    self.result=self.review;
    self.resultDirectory=self.reviewDir;
    self.slider.maxValue=[self.review[@"overlays"] count]-1;
    self.qualityLabel.stringValue=@"Исходные кадры RGB без автоматических меток";
    self.metricLabel.stringValue=@"Ручная разметка начальных контактов";
    [self changeFrame:nil];
    [self setStatus:@"Проверьте предложенный участок. Без плоскости доступен ориентир каденса, без скорости недоступны длины." error:NO];
    [self updateControls];
}

- (void)stepBack:(id)sender { self.slider.doubleValue-=1; [self changeFrame:nil]; }
- (void)stepNext:(id)sender { self.slider.doubleValue+=1; [self changeFrame:nil]; }
- (void)tag:(NSString *)side
{
    NSDictionary *frame=self.review[@"overlays"][(NSUInteger)llround(self.slider.doubleValue)];
    double t=[frame[@"s"] doubleValue];
    if (side && (t<gait::decimal(self.startTime.stringValue.UTF8String).value_or(INFINITY) ||
                 t>gait::decimal(self.endTime.stringValue.UTF8String).value_or(-1)))
    { [self setStatus:@"Кадр вне границ участка" error:YES]; return; }
    self.labels[frame[@"frame"]]=side;
    [self changeFrame:nil];
}
- (void)tagLeft:(id)sender { [self tag:@"L"]; }
- (void)tagRight:(id)sender { [self tag:@"R"]; }
- (void)untag:(id)sender { [self tag:nil]; }
- (void)exportCSV:(id)sender
{
    if (!self.labels.count) { [self setStatus:@"Сначала отметьте кадры контактов" error:YES]; return; }
    NSMutableString *csv=[NSMutableString stringWithString:@"side,color_number\n"];
    for (NSDictionary *frame in self.review[@"overlays"])
    {
        NSNumber *n=frame[@"frame"];
        if (NSString *side=self.labels[n])
        {
            double t=[frame[@"s"] doubleValue];
            if (t<gait::decimal(self.startTime.stringValue.UTF8String).value_or(INFINITY) ||
                t>gait::decimal(self.endTime.stringValue.UTF8String).value_or(-1))
            { [self setStatus:@"Метка вне изменённых границ. Исправьте участок" error:YES]; return; }
            [csv appendFormat:@"%@,%@\n",side,n];
        }
    }
    NSURL *path=[self.reviewDir URLByAppendingPathComponent:[NSUUID.UUID.UUIDString stringByAppendingPathExtension:@"csv"]];
    if (![csv writeToURL:path atomically:YES encoding:NSUTF8StringEncoding error:nil])
    { [self setStatus:@"Ошибка экспорта CSV" error:YES]; return; }
    self.manual=path;
    self.manualButton.title=@"CSV выбран";
    [self setStatus:[NSString stringWithFormat:@"Сохранено %lu меток. CSV выбран для сравнения.",self.labels.count] error:NO];
    [NSWorkspace.sharedWorkspace activateFileViewerSelectingURLs:@[path]];
}

- (void)chooseCal:(id)sender
{
    if (self.image.corners)
    {
        if (self.image.corners.count!=8) { [self setStatus:@"Отметьте четыре угла внутри ленты" error:YES]; return; }
        NSURL *out=[[self sessionRoot] URLByAppendingPathComponent:[@"plane-" stringByAppendingString:NSUUID.UUID.UUIDString]];
        NSMutableArray *args=[NSMutableArray arrayWithArray:@[@"belt",self.calSource.path,out.path]];
        for (NSNumber *v in self.image.corners) [args addObject:v.stringValue];
        self.image.corners=nil;
        self.fit.title=@"Создать из CAL…";
        self.calSource=nil;
        [self launch:args at:out recording:NO];
    }
    else if (NSURL *file=chooseFile(@[@"db3"]))
    {
        self.calSource=file;
        self.floor=nil;
        self.floorButton.title=@"Плоскость полотна…";
        [self clearResult];
        [self inspect:file];
    }
}

- (void)confirmPlane:(NSURL *)file
{
    auto dir=file.URLByDeletingLastPathComponent;
    auto meta=readJSON([dir URLByAppendingPathComponent:@"calibration.json"]);
    NSAlert *alert=[NSAlert new];
    alert.messageText=@"Проверьте установку перед применением";
    NSString *details=@"Внешний TXT. Проверьте происхождение, масштаб и направление вручную.";
    if (meta)
    {
        auto image=[[NSImageView alloc] initWithFrame:NSMakeRect(0,0,480,270)];
        image.image=[[NSImage alloc] initWithContentsOfURL:[dir URLByAppendingPathComponent:@"belt.jpg"]];
        image.imageScaling=NSImageScaleProportionallyUpOrDown;
        alert.accessoryView=image;
        details=[NSString stringWithFormat:@"Масштаб %.6f м/ед. · принято %@/%@ · отклонения, мм, медиана %.1f, P95 %.1f. Бирюзовая сторона ведёт к белому кольцу.",
            [meta[@"scale_m"] doubleValue],meta[@"inliers"],meta[@"points"],[meta[@"median_mm"] doubleValue],[meta[@"p95_mm"] doubleValue]];
    }
    alert.informativeText=[details stringByAppendingString:@"\nПодтвердите, что камера, положение полотна и наклон не менялись, ось направлена вперёд по ходу человека. При изменениях снимите новый CAL."];
    [alert addButtonWithTitle:@"Сбросить"];
    [alert addButtonWithTitle:@"Подтверждаю"];
    self.floor=[alert runModal]==NSAlertSecondButtonReturn?file:nil;
    self.floorButton.title=self.floor?@"Полотно задано":@"Плоскость полотна…";
    [self setStatus:self.floor?@"Плоскость принята для этой записи":@"Плоскость сброшена. Доступна оценка ритма" error:NO];
}

- (void)selectRecording:(NSURL *)url
{
    if (!url || self.task || self.countdown)
        return;
    if ([self.recording isEqual:url] && self.review && !self.image.corners)
    { [self blindReview:nil]; return; }
    self.calSource=nil;
    self.image.corners=nil;
    self.fit.title=@"Создать из CAL…";
    self.review=nil;
    self.labels=[NSMutableDictionary dictionary];
    self.extent=0;
    self.belt.stringValue=@"";
    self.steady.state=NSControlStateValueOff;
    self.recording = url;
    self.floor = nil;
    self.manual = nil;
    self.startTime.stringValue = @"";
    self.endTime.stringValue = @"";
    self.floorButton.title = self.treadmill ? @"Плоскость полотна…" : @"Плоскость пола…";
    self.manualButton.title = @"Ручная разметка…";
    [self clearResult];
    self.sourceLabel.stringValue = url.lastPathComponent;
    [self setStatus:@"Запись выбрана" error:NO];
    if (self.treadmill)
    {
        auto meta=readJSON([url.URLByDeletingLastPathComponent URLByAppendingPathComponent:@"session.json"]);
        if ([meta[@"participant"] isKindOfClass:NSString.class]) self.participant.stringValue=meta[@"participant"];
        if ([meta[@"belt_input_kmh"] isKindOfClass:NSString.class]) self.belt.stringValue=meta[@"belt_input_kmh"];
        if (![url.URLByDeletingLastPathComponent.lastPathComponent hasPrefix:@"CAL-"]) [self inspect:url];
    }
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
        if (self.treadmill) { [self confirmPlane:url]; return; }
        self.floor = url;
        self.floorButton.title = self.treadmill ? @"Полотно задано" : @"Плоскость пола выбрана";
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

- (void)announce:(NSString *)message
{
    if (self.voice.running)
        [self.voice terminate];
    self.voice = [[NSTask alloc] init];
    self.voice.executableURL = [NSURL fileURLWithPath:@"/usr/bin/say"];
    self.voice.arguments = @[@"-v",@"Milena",@"-r",@"190",message];
    if (![self.voice launchAndReturnError:nil])
        NSBeep();
}

- (void)beginCapture:(NSString *)kind seconds:(double)seconds
{
    NSURL *root = [self sessionRoot];
    NSString *code = [self code];
    if (!root || !code || self.task)
        return;
    self.calSource=nil;
    self.image.corners=nil;
    self.fit.title=@"Создать из CAL…";
    if (self.treadmill)
    {
        self.floor=nil;
        self.floorButton.title=@"Плоскость полотна…";
    }
    self.previewOnly = [kind isEqualToString:@"preview"];
    self.floorCapture = [kind isEqualToString:@"CAL"];
    self.firstPairTime = 0;
    self.walkingCue = NO;
    self.stopping = NO;
    NSString *name = [NSString stringWithFormat:@"%@-%@-%@",kind,code,NSUUID.UUID.UUIDString];
    NSURL *session = [root URLByAppendingPathComponent:name];
    [self clearResult];
    NSMutableArray *args=[NSMutableArray arrayWithArray:@[self.previewOnly ? @"preview" : @"record",session.path,code,
                   [NSString stringWithFormat:@"%.3f",seconds],@"--guided"]];
    if ([kind isEqual:@"treadmill"])
    {
        [args addObject:@"--treadmill"];
        if (self.belt.stringValue.length) [args addObjectsFromArray:@[@"--belt-kmh",self.belt.stringValue]];
    }
    [self launch:args at:session recording:!self.previewOnly];
}

- (IBAction)recordFloor:(id)sender
{
    (void)sender;
    [self announce:@"Оставьте дорожку пустой"];
    [self beginCapture:@"CAL" seconds:5];
}

- (IBAction)startRecording:(id)sender
{
    (void)sender;
    if (self.task || self.countdown || ![self code])
        return;
    if (![self validBelt]) return;
    double seconds = self.seconds.doubleValue;
    if (!std::isfinite(seconds) || seconds < 1 || seconds > 120 || (self.labMode && seconds < 6))
    {
        [self setStatus:self.labMode ? @"Для прохода задайте от 6 до 120 с." : @"Укажите от 1 до 120 с." error:YES];
        return;
    }
    if (!self.labMode)
    {
        [self beginCapture:@"walk" seconds:seconds];
        return;
    }
    self.lastCount = 0;
    self.countdownEnd = NSProcessInfo.processInfo.systemUptime + (self.treadmill ? 20 : 7);
    self.countdown = [NSTimer scheduledTimerWithTimeInterval:0.1 target:self selector:@selector(prepareWalk:)
                                                   userInfo:nil repeats:YES];
    [self updateControls];
    [self prepareWalk:self.countdown];
    [self announce:self.treadmill ? @"До записи двадцать секунд. Идите в ровном темпе." :
                                    @"Встаньте перед началом дорожки. Ждите команды."];
}

- (void)prepareWalk:(NSTimer *)timer
{
    NSInteger left = std::ceil(self.countdownEnd - NSProcessInfo.processInfo.systemUptime);
    if (left <= 0)
    {
        [timer invalidate];
        self.countdown = nil;
        [self beginCapture:self.treadmill ? @"treadmill" : @"walk" seconds:self.seconds.doubleValue];
        [self updateControls];
        return;
    }
    if (left == self.lastCount)
        return;
    self.lastCount = left;
    self.frameLabel.stringValue = [NSString stringWithFormat:@"До включения камеры — %ld с", (long)left];
    [self setStatus:self.treadmill ? @"К началу записи шаг должен быть ровным. Сохраняйте скорость полотна." :
                                     @"Встаньте перед A. Начинайте движение только по команде «Идите»." error:NO];
    if (left <= 3)
        [self announce:@[@"",@"Один",@"Два",@"Три"][left]];
}

- (IBAction)startPreview:(id)sender
{
    (void)sender;
    [self beginCapture:@"preview" seconds:120];
}

- (IBAction)stopRecording:(id)sender
{
    (void)sender;
    if (self.countdown)
    {
        [self.countdown invalidate];
        self.countdown = nil;
        self.frameLabel.stringValue = @"Подготовка отменена";
        [self announce:@"Отмена"];
        [self setStatus:@"Запуск отменён" error:NO];
        [self updateControls];
        return;
    }
    if (self.recordingActive && self.task.running && !self.stopping)
    {
        // A user process cannot send SIGINT directly to a privileged camera worker.
        NSString *stop = [self.activeSession.path stringByAppendingPathExtension:@"stop"];
        if (![NSFileManager.defaultManager createFileAtPath:stop contents:nil attributes:nil])
        {
            [self setStatus:@"Ошибка остановки. Дождитесь автоматического завершения." error:YES];
            return;
        }
        self.stopping = YES;
        self.stopButton.enabled = NO;
        [self setStatus:@"Остановка камеры…" error:NO];
    }
}

- (void)boundsChanged:(NSNotification *)note
{
    if (!self.treadmill) return;
    self.steady.state=NSControlStateValueOff;
    auto a=gait::decimal(self.startTime.stringValue.UTF8String), b=gait::decimal(self.endTime.stringValue.UTF8String);
    if (!a || !b || *a>=*b || *b>self.extent+.001 || *b-*a<4)
        [self setStatus:[NSString stringWithFormat:@"Проверьте границы 0–%.3f с. Для оценки ритма нужно от 4 с.",self.extent] error:YES];
    else
        [self setStatus:@"Проверьте равномерность на новом участке. Число пар обновится при обработке." error:NO];
}
- (BOOL)validBelt
{
    if (!self.treadmill || !self.belt.stringValue.length ||
        gait::decimal(self.belt.stringValue.UTF8String).value_or(0)>0) return YES;
    [self setStatus:@"Скорость полотна должна быть положительным числом в км/ч. Для расчёта времени оставьте поле пустым." error:YES];
    return NO;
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
    if (self.treadmill)
    {
        if (![self validBelt]) return;
        auto a=gait::decimal(start.UTF8String),b=gait::decimal(end.UTF8String);
        if (!a || !b || *a>=*b || *b>self.extent+.001 || *b-*a<4)
        {
            [self setStatus:[NSString stringWithFormat:@"Нужен участок от 4 с в пределах 0–%.3f с. Начало должно быть раньше конца.",self.extent] error:YES];
            return;
        }
        BOOL same=[start isEqual:self.suggestedStart] && [end isEqual:self.suggestedEnd];
        [arguments addObjectsFromArray:@[@"--mode",@"treadmill",@"--window",same?@"paired":@"edited",
            @"--steady",self.steady.state==NSControlStateValueOn?@"yes":@"no"]];
        if (self.belt.stringValue.length) [arguments addObjectsFromArray:@[@"--belt-kmh",self.belt.stringValue]];
        if (self.floor) [arguments addObjectsFromArray:@[@"--setup",@"confirmed"]];
    }
    if (start.length || end.length)
    {
        if (!start.length || !end.length || gait::decimal(start.UTF8String).value_or(INFINITY) >= gait::decimal(end.UTF8String).value_or(-1))
        {
            [self setStatus:@"Укажите начало и конец участка ходьбы в секундах." error:YES];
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
    if (self.labMode && (recording || previewOnly))
    {
        task.executableURL = [NSURL fileURLWithPath:@"/usr/bin/sudo"];
        task.arguments = [@[@"-n",@GAIT_CLI_PATH] arrayByAddingObjectsFromArray:arguments];
    }
    else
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
            if (recording || previewOnly)
            {
                [NSFileManager.defaultManager removeItemAtURL:[output URLByAppendingPathExtension:@"stop"] error:nil];
                strongSelf.frameLabel.stringValue = @"Камера остановлена";
            }
            [strongSelf.progress stopAnimation:nil];
            if (finished.terminationStatus != 0)
            {
                if (strongSelf.verify) exit(1);
                strongSelf.calSource=nil;
                NSString *message = [NSString stringWithContentsOfURL:logURL encoding:NSUTF8StringEncoding error:nil];
                NSString *line = [message stringByTrimmingCharactersInSet:NSCharacterSet.whitespaceAndNewlineCharacterSet];
                line = [line componentsSeparatedByCharactersInSet:NSCharacterSet.newlineCharacterSet].lastObject;
                if (recording || previewOnly)
                {
                    [strongSelf announce:@"Ошибка камеры. Проверьте сообщение на экране."];
                    if ([message containsString:@"sudo:"])
                        line = @"Повторите запуск lab.command из Terminal и введите пароль macOS.";
                }
                if (!line.length)
                    line = @"Нет подробностей";
                [strongSelf setStatus:[NSString stringWithFormat:@"%@  Журнал %@",line,logURL.lastPathComponent] error:YES];
            }
            else if ([arguments.firstObject isEqual:@"inspect"])
                [strongSelf presentReview:output];
            else if ([arguments.firstObject isEqual:@"belt"])
            {
                if (strongSelf.review) [strongSelf blindReview:nil];
                [strongSelf confirmPlane:[output URLByAppendingPathComponent:@"plane.txt"]];
                [NSWorkspace.sharedWorkspace activateFileViewerSelectingURLs:@[[output URLByAppendingPathComponent:@"plane.txt"]]];
                NSLog(@"CAL %@",output.path);
            }
            else if (recording)
            {
                [strongSelf selectRecording:[output URLByAppendingPathComponent:@"recording.db3"]];
                [[NSSound soundNamed:@"Glass"] play];
                [strongSelf announce:strongSelf.stopping ? @"Запись остановлена" : @"Запись сохранена"];
                NSString *message = strongSelf.stopping ? @"Запись остановлена досрочно" : @"Запись сохранена";
                [strongSelf setStatus:[NSString stringWithFormat:@"%@ · %@",message,output.lastPathComponent] error:NO];
                NSLog(@"Сеанс %@",output.path);
            }
            else if (previewOnly)
            {
                [strongSelf setStatus:strongSelf.treadmill ? @"Снимите пустое полотно один раз, затем запишите ходьбу." :
                    @"Предпросмотр завершён. Выберите «Снять пол» или «Записать проход»." error:NO];
                [NSFileManager.defaultManager removeItemAtURL:output error:nil];
            }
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
        self.previewTimer = [NSTimer scheduledTimerWithTimeInterval:0.1 target:self selector:@selector(refreshPreview:)
                                                         userInfo:nil repeats:YES];
    [self.progress startAnimation:nil];
    NSString *message=@"Проверка записи…";
    if ([arguments.firstObject isEqual:@"belt"]) message=@"Расчёт плоскости полотна…";
    if ([arguments.firstObject isEqual:@"analyze"])
        message=self.treadmill && (!self.floor || !self.steady.state) ?
            @"Оценка ритма. Для контактов подтвердите плоскость и равномерность." : @"Декодирование записи и оценка позы…";
    [self setStatus:self.recordingActive ? @"Подключение D455f…" : message error:NO];
    [self updateControls];
}

- (void)refreshPreview:(NSTimer *)timer
{
    (void)timer;
    NSURL *url = [self.activeSession URLByAppendingPathComponent:@"preview.jpg"];
    NSDictionary *attrs = [NSFileManager.defaultManager attributesOfItemAtPath:url.path error:nil];
    NSDate *modified = attrs.fileModificationDate;
    if (!modified || modified.timeIntervalSinceNow < -0.75)
    {
        if (self.firstPairTime && !self.stopping)
        {
            self.frameLabel.stringValue = @"Кадры не поступают";
            [self setStatus:self.previewOnly ? @"Ожидание камеры…" : @"Ожидание кадров или проверка файла…" error:NO];
        }
        return;
    }
    NSImage *image = [[NSImage alloc] initWithContentsOfURL:url];
    if (!image || self.stopping)
        return;
    self.image.image = image;
    const auto now = NSProcessInfo.processInfo.systemUptime;
    if (!self.firstPairTime)
    {
        self.firstPairTime = now;
        if (self.previewOnly)
            [self announce:@"Настройте кадр. Затем нажмите остановить."];
        else if (self.floorCapture)
            [self announce:self.treadmill ? @"Снимаю пустое полотно" : @"Запись пола. Подождите."];
        else if (self.treadmill)
        {
            [[NSSound soundNamed:@"Ping"] play];
            [self announce:@"Запись началась. Продолжайте идти."];
        }
        else
            [self announce:self.labMode ? @"Запись началась" : @"Идёт запись"];
    }
    if (self.previewOnly)
    {
        self.frameLabel.stringValue = @"Предпросмотр D455f · RGB и глубина поступают";
        [self setStatus:self.treadmill ? @"Проверьте, что видны голова, обе стопы и полотно. Затем нажмите «Остановить»." :
                                         @"Проверьте стопы и метки A, B, C. Затем нажмите «Остановить»." error:NO];
        return;
    }
    const double elapsed = now - self.firstPairTime;
    self.frameLabel.stringValue = [NSString stringWithFormat:@"●  Идёт запись   %.1f с",elapsed];
    if (self.floorCapture)
        [self setStatus:@"Оставьте дорожку пустой до сохранения записи." error:NO];
    else if (self.treadmill)
        [self setStatus:@"Идёт запись. Продолжайте ходьбу в том же темпе." error:NO];
    else if (self.labMode && !self.walkingCue)
    {
        if (elapsed < 2)
            [self setStatus:@"Идёт запись. Стойте перед A, ждите команды." error:NO];
        else
        {
            self.walkingCue = YES;
            [self setStatus:@"ИДИТЕ — пройдите прямо за отметку B." error:NO];
            [[NSSound soundNamed:@"Ping"] play];
            [self announce:@"Идите"];
        }
    }
    else if (!self.labMode)
        [self setStatus:@"Идёт запись" error:NO];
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
        if (self.verify) exit(1);
        [self setStatus:@"Не удалось открыть результат обработки (result.json)." error:YES];
        return;
    }
    if ([payload[@"source"] isKindOfClass:NSString.class])
    {
        NSURL *source = [NSURL fileURLWithPath:payload[@"source"]];
        if (![source isEqual:self.recording])
        {
            self.floor=self.manual=nil;
            self.review=nil;
            self.belt.stringValue=@"";
            self.steady.state=NSControlStateValueOff;
            self.floorButton.title=self.treadmill?@"Плоскость полотна…":@"Плоскость пола…";
            self.manualButton.title=@"Ручная разметка…";
            self.startTime.stringValue=self.endTime.stringValue=@"";
            self.extent=0;
        }
        [self clearResult];
        self.image.corners=nil;
        self.calSource=nil;
        self.fit.title=@"Создать из CAL…";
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
        NSString *name=row[0];
        if ([payload[@"settings"][@"walking_mode"] isEqual:@"treadmill"])
        {
            if ([row[2] isEqual:@"cadence_steps_min"]) name=@"Каденс по контактам";
            if ([row[2] isEqual:@"speed_m_s"]) name=@"Измеренная скорость";
        }
        [lines addObject:[NSString stringWithFormat:@"%@   %@",name,formatted]];
    }
    if ([payload[@"settings"][@"walking_mode"] isEqual:@"treadmill"])
    {
        NSDictionary *settings=payload[@"settings"];
        if (!self.review && payload[@"full"])
        {
            self.extent=[payload[@"full"][@"extent"] doubleValue];
            self.startTime.stringValue=[settings[@"start_s"] stringValue];
            self.endTime.stringValue=[settings[@"end_s"] stringValue];
            if ([settings[@"belt_input_kmh"] isKindOfClass:NSString.class]) self.belt.stringValue=settings[@"belt_input_kmh"];
        }
        if (payload[@"full"]) self.qualityLabel.stringValue=[NSString stringWithFormat:@"Файл %@/%@ пар · участок %@/%@\nБез позы %@ · несколько людей %@",
            payload[@"full"][@"paired"],payload[@"full"][@"expected"],payload[@"paired"],payload[@"expected_pairs"],
            quality[@"frames_without_pose"],quality[@"frames_multiple_people"]];
        for (NSString *joint in @[@"hip",@"knee",@"ankle",@"heel",@"foot_index"])
        {
            NSString *title=@{@"hip":@"Таз",@"knee":@"Колено",@"ankle":@"Голеностоп",@"heel":@"Пятка",@"foot_index":@"Носок"}[joint];
            NSDictionary *joints=quality[@"joints"];
            self.qualityLabel.stringValue=[self.qualityLabel.stringValue stringByAppendingFormat:@"\n%@ 3D Л/П  %@/%@",title,
                joints[[@"left_" stringByAppendingString:joint]][@"valid_3d"],joints[[@"right_" stringByAppendingString:joint]][@"valid_3d"]];
        }
        id approx=m[@"approx_cadence_steps_min"];
        [lines insertObject:[approx isKindOfClass:NSNumber.class]?[NSString stringWithFormat:@"≈ %.1f шаг/мин по ритму",[approx doubleValue]]:@"Ритм не определён" atIndex:0];
        id belt=settings[@"belt_speed_input_m_s"];
        [lines insertObject:[belt isKindOfClass:NSNumber.class]?[NSString stringWithFormat:@"Задано %.3f м/с · длины оценочные",[belt doubleValue]]:@"Скорость полотна не задана" atIndex:1];
        [lines addObject:@"○ кандидат   ● контакт"];
        [lines addObjectsFromArray:[NSOrderedSet orderedSetWithArray:payload[@"unavailable"]?[payload[@"unavailable"] allValues]:@[]].array];
    }
    self.trajectory.events=payload[@"candidates"];
    self.metricLabel.stringValue = [lines componentsJoinedByString:@"\n"];
    self.metricLabel.toolTip=self.metricLabel.stringValue;
    self.trajectory.samples = payload[@"trajectory"];
    self.trajectory.axis = [payload[@"trajectory_axis"] isEqual:@"along"] ?
        @"Пятки · продольная ось, м" : @"Пятки · глубина RGB, м";
    if ([payload[@"trajectory_axis"] hasPrefix:@"toe_"])
        self.trajectory.axis=[payload[@"trajectory_units"] isEqual:@"m"]?@"Носок относительно таза, м":@"Носок относительно таза, пикс.";
    [self.trajectory setNeedsDisplay:YES];
    [self changeFrame:nil];
    NSString *reason = [payload[@"reason"] isKindOfClass:NSString.class] ? payload[@"reason"] : @"";
    [self setStatus:reason.length ? reason : @"Расчёт завершён" error:NO];
    [self updateControls];
    if (self.verify && !self.snapshotRequested)
    {
        if (!self.result || !self.metricLabel.stringValue.length) exit(1);
        [NSApp terminate:nil];
    }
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
    if (self.verify) [NSApp terminate:nil];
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
    if (![relative hasPrefix:self.blind?@"preview/":@"overlay/"] || [relative containsString:@".."])
        return;
    self.image.image = [[NSImage alloc] initWithContentsOfURL:[self.resultDirectory URLByAppendingPathComponent:relative]];
    NSMutableString *caption = [NSMutableString stringWithFormat:@"Кадр %@    %.3f с",frame[@"frame"],[frame[@"s"] doubleValue]];
    for (NSDictionary *contact in self.result[@"contacts"])
        if ([contact[@"frame"] isEqual:frame[@"frame"]])
            [caption appendString:[contact[@"side"] isEqual:@"L"] ? @"    ·    Левая стопа" : @"    ·    Правая стопа"];
    if (self.blind)
        [caption appendFormat:@" · %@ · всего %lu",self.labels[frame[@"frame"]]?self.labels[frame[@"frame"]]:@"без метки",self.labels.count];
    for (NSDictionary *event in self.result[@"candidates"])
        if ([event[@"frame"] isEqual:frame[@"frame"]] && ![event[@"accepted"] boolValue])
            [caption appendFormat:@" · %@ ?",event[@"side"]];
    self.trajectory.cursor=[frame[@"s"] doubleValue];
    [self.trajectory setNeedsDisplay:YES];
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
