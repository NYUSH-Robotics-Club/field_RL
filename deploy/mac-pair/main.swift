import AppKit
import WebKit

// The two web views load the team's existing WebGL client independently. Input
// routing is restricted to our own foreground window, never to the whole Mac.
let app = NSApplication.shared
let room = CommandLine.arguments.dropFirst().first.flatMap(URL.init(string:))
    ?? URL(string:"http://127.0.0.1:8765/")!
let keymap: [UInt16:(Int,String)] = [
    13:(0,"KeyW"),0:(0,"KeyA"),1:(0,"KeyS"),2:(0,"KeyD"),12:(0,"KeyQ"),14:(0,"KeyE"),
    49:(0,"Space"),126:(1,"KeyW"),125:(1,"KeyS"),123:(1,"KeyA"),124:(1,"KeyD"),
    38:(1,"KeyQ"),40:(1,"KeyE"),36:(1,"Space"),56:(0,"ShiftLeft"),60:(1,"ShiftRight")
]

class Pair: NSObject, NSApplicationDelegate, NSWindowDelegate, WKScriptMessageHandler, WKNavigationDelegate, WKUIDelegate {
    var window: NSWindow!
    var views = [WKWebView]()
    var pressed = Set<UInt16>()
    var monitor: Any?
    var blueStarted = false
    var status = ["红方连接中","蓝方连接中"]
    func applicationDidFinishLaunching(_ note: Notification) {
        let menu = NSMenu()
        let item = NSMenuItem()
        menu.addItem(item)
        item.submenu = NSMenu()
        item.submenu?.addItem(withTitle:"关闭双客户端",action:#selector(NSApplication.terminate(_:)),keyEquivalent:"q")
        app.mainMenu=menu
        let rect = NSScreen.main!.visibleFrame.insetBy(dx:4,dy:4)
        window = NSWindow(contentRect:rect,styleMask:[.titled,.closable,.resizable,.miniaturizable],backing:.buffered,defer:false)
        window.setFrame(rect,display:false)
        window.title = "RM Sim  ·  双客户端"
        window.minSize = NSSize(width:1110,height:580)
        window.delegate = self
        window.isReleasedWhenClosed=false
        window.appearance=NSAppearance(named:.darkAqua)
        let root=window.contentView!
        root.wantsLayer=true
        root.layer?.backgroundColor=NSColor(calibratedRed:0.04,green:0.09,blue:0.14,alpha:1).cgColor
        for i in 0...1 {
            let cfg=WKWebViewConfiguration()
            cfg.websiteDataStore=WKWebsiteDataStore.nonPersistent()
            let source=try! String(contentsOf:Bundle.main.url(forResource:"pair",withExtension:"js")!,encoding:.utf8)
            cfg.userContentController.addUserScript(WKUserScript(source:"const pairSide=\(i);\n"+source,injectionTime:.atDocumentEnd,forMainFrameOnly:true))
            cfg.userContentController.add(self,name:"pairStatus")
            let v=WKWebView(frame:.zero,configuration:cfg)
            v.navigationDelegate=self
            v.uiDelegate=self
            views.append(v)
            v.translatesAutoresizingMaskIntoConstraints=false
            root.addSubview(v)
            let heading=NSTextField(labelWithString:i==0 ?
                "左席     W A S D  移动     Q / E  转向     左 Shift  加速     空格  制动" :
                "右席     ↑ ↓ ← →  移动     J / K  转向     右 Shift  加速     回车  制动")
            heading.font=NSFont.systemFont(ofSize:13,weight:.semibold)
            heading.textColor=i==0 ? NSColor(red:1,green:0.52,blue:0.53,alpha:1) : NSColor(red:0.45,green:0.77,blue:1,alpha:1)
            heading.translatesAutoresizingMaskIntoConstraints=false
            root.addSubview(heading)
            NSLayoutConstraint.activate([
                v.topAnchor.constraint(equalTo:root.topAnchor,constant:36),
                v.bottomAnchor.constraint(equalTo:root.bottomAnchor),
                v.leadingAnchor.constraint(equalTo:i==0 ? root.leadingAnchor:root.centerXAnchor,constant:i==0 ? 0:2),
                v.trailingAnchor.constraint(equalTo:i==0 ? root.centerXAnchor:root.trailingAnchor,constant:i==0 ? -2:0),
                heading.centerXAnchor.constraint(equalTo:v.centerXAnchor),
                heading.centerYAnchor.constraint(equalTo:root.topAnchor,constant:18)
            ])
        }
        monitor=NSEvent.addLocalMonitorForEvents(matching:[.keyDown,.keyUp,.flagsChanged]) { [weak self] e in
            guard let s=self,e.window===s.window,s.window.isKeyWindow,let (idx,code)=keymap[e.keyCode] else{return e}
            if e.modifierFlags.intersection([.command,.control,.option]) != [] {s.releaseAll();return e}
            if e.isARepeat {return nil}
            let down=e.type == .flagsChanged ? (e.modifierFlags.contains(.shift) && !s.pressed.contains(e.keyCode)) : e.type == .keyDown
            if down {s.pressed.insert(e.keyCode)} else {s.pressed.remove(e.keyCode)}
            s.key(idx,code,down)
            return nil
        }
        window.makeKeyAndOrderFront(nil)
        app.activate(ignoringOtherApps:true)
        views[0].load(URLRequest(url:room))
    }
    func key(_ i:Int,_ code:String,_ down:Bool){
        views[i].evaluateJavaScript("window.pairInput?.('\(code)',\(down))",completionHandler:nil)
    }
    func releaseAll(){
        for k in pressed {if let (i,code)=keymap[k] {key(i,code,false)}}
        pressed.removeAll()
    }
    func windowDidResignKey(_ n:Notification){ releaseAll() }
    func applicationDidResignActive(_ n:Notification){ releaseAll() }
    func applicationShouldTerminateAfterLastWindowClosed(_ app:NSApplication)->Bool {true}
    func windowWillClose(_ n:Notification) {
        releaseAll()
        if let m=monitor {NSEvent.removeMonitor(m)}
        for view in views {view.configuration.userContentController.removeScriptMessageHandler(forName:"pairStatus")}
    }
    func userContentController(_ c:WKUserContentController,didReceive message:WKScriptMessage){
        guard let body=message.body as? String,let i=views.firstIndex(where:{$0 === message.webView}) else {return}
        status[i]=body
        window.title="RM Sim   ·   "+status.joined(separator:"     /     ")
        if i==0 && !blueStarted && body.contains("方 ") {
            blueStarted=true
            views[1].load(URLRequest(url:room))
        }
    }
    func webView(_ webView:WKWebView,decidePolicyFor action:WKNavigationAction,decisionHandler:@escaping (WKNavigationActionPolicy)->Void) {
        let u=action.request.url
        decisionHandler(u?.host==room.host && u?.port==room.port && u?.scheme==room.scheme ? .allow:.cancel)
    }
    func webView(_ webView:WKWebView,runOpenPanelWith parameters:WKOpenPanelParameters,initiatedByFrame frame:WKFrameInfo,completionHandler:@escaping ([URL]?)->Void) {
        let panel=NSOpenPanel()
        panel.allowsMultipleSelection=false
        panel.beginSheetModal(for:window){response in completionHandler(response == .OK ? panel.urls:nil)}
    }
}
let delegate = Pair()
app.setActivationPolicy(.regular)
app.delegate = delegate
app.run()
