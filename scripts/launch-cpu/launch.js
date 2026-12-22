// Warm files, fresh process. Observe metadata only. Never terminate an existing instance.
ObjC.import("AppKit")
ObjC.import("CoreGraphics")
const ws = $.NSWorkspace.sharedWorkspace
const url = ws.URLForApplicationWithBundleIdentifier(id)
const mono = () => $.NSProcessInfo.processInfo.systemUptime
function waitStep() {
    $.NSRunLoop.currentRunLoop.runUntilDate($.NSDate.dateWithTimeIntervalSinceNow(0.025))
}
function visible(pid) {
    const windows = ObjC.deepUnwrap(ObjC.castRefToObject($.CGWindowListCopyWindowInfo(17, 0)))
    return windows.some(w => w.kCGWindowOwnerPID === pid && w.kCGWindowLayer === 0 &&
        w.kCGWindowAlpha > 0 && w.kCGWindowBounds.Width >= 120 && w.kCGWindowBounds.Height >= 120)
}
for (let i=0; i<runs; ++i) {
    const existing = $.NSRunningApplication.runningApplicationsWithBundleIdentifier(id).js.map(a=>a.processIdentifier)
    if (id === 'com.apple.calculator' && existing.length !== 0) {
        console.log('skip existing Calculator')
        break
    }
    const epoch = Date.now()
    const start = mono()
    const elapsed = () => Math.round((mono()-start)*1000)
    const app = ws.launchApplicationAtURLOptionsConfigurationError(url, $.NSWorkspaceLaunchNewInstance, $(), null)
    const pid = app.processIdentifier
    if (!pid || existing.includes(pid)) {
        console.log('skip reused process')
        break
    }
    const returned = elapsed()
    let active = -1, launched = -1, window = -1
    while (elapsed()<9000 && !app.terminated) {
        if (active<0 && ws.frontmostApplication.processIdentifier===pid) active=elapsed()
        if (launched<0 && app.finishedLaunching) launched=elapsed()
        if (window<0 && visible(pid)) window=elapsed()
        if (active>=0 && launched>=0 && window>=0) break
        waitStep()
    }
    console.log('launch',epoch,pid,returned,active,launched,window,elapsed())
    if (window<0 || launched<0 || pid<=0) break
    const done = mono()
    while (mono()-done<1.0) waitStep()
    if (ws.frontmostApplication.processIdentifier!==pid) break
    app.terminate
    const until=mono()+2
    while (!app.terminated && mono()<until) waitStep()
    for(let j=0;j<25;j++) waitStep()
}
