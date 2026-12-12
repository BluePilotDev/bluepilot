import Capacitor
import Network
import NetworkExtension
import UIKit

final class CompanionTabController: UIViewController, UITabBarDelegate, UIGestureRecognizerDelegate {
    private let appController = CompanionBridgeViewController()
    private let tabBar = UITabBar()
    private let tabs = [
        ("Home", "house", "home"),
        ("Device", "cpu", "device"),
        ("Routes", "road.lanes", "routes"),
        ("Logs", "list.bullet.rectangle", "logs"),
        ("Settings", "slider.horizontal.3", "settings"),
    ]

    override func viewDidLoad() {
        super.viewDidLoad()
        // Theme base (--bg #020814); keep in step with src/styles/glass.css.
        view.backgroundColor = UIColor(red: 0.008, green: 0.031, blue: 0.078, alpha: 1)

        // The system material: Liquid Glass on iOS 26, a translucent blur before it. The page scrolls under it.
        let appearance = UITabBarAppearance()
        appearance.configureWithDefaultBackground()
        let inactive = UIColor(red: 0.624, green: 0.690, blue: 0.800, alpha: 1)
        let highlight = UIColor(red: 0.424, green: 0.761, blue: 1, alpha: 1)
        for layout in [appearance.stackedLayoutAppearance, appearance.inlineLayoutAppearance,
                       appearance.compactInlineLayoutAppearance] {
            layout.normal.iconColor = inactive
            layout.normal.titleTextAttributes = [.foregroundColor: inactive]
            layout.selected.iconColor = highlight
            layout.selected.titleTextAttributes = [.foregroundColor: highlight]
        }
        tabBar.standardAppearance = appearance
        tabBar.scrollEdgeAppearance = appearance
        tabBar.overrideUserInterfaceStyle = .dark
        tabBar.tintColor = highlight
        tabBar.unselectedItemTintColor = inactive
        tabBar.items = tabs.enumerated().map { index, tab in
            UITabBarItem(title: tab.0, image: UIImage(systemName: tab.1), tag: index)
        }
        tabBar.selectedItem = tabBar.items?.first
        tabBar.delegate = self
        // Hidden while the page shows its splash; the page reveals it (revealTabBar), or this does after 4 s.
        tabBar.alpha = 0
        DispatchQueue.main.asyncAfter(deadline: .now() + 4) { [weak self] in self?.revealTabBar() }

        addChild(appController)
        let appView = appController.view!
        appView.translatesAutoresizingMaskIntoConstraints = false
        tabBar.translatesAutoresizingMaskIntoConstraints = false
        view.addSubview(appView)
        view.addSubview(tabBar)
        NSLayoutConstraint.activate([
            appView.topAnchor.constraint(equalTo: view.topAnchor),
            appView.leadingAnchor.constraint(equalTo: view.leadingAnchor),
            appView.trailingAnchor.constraint(equalTo: view.trailingAnchor),
            appView.bottomAnchor.constraint(equalTo: view.bottomAnchor),
            tabBar.leadingAnchor.constraint(equalTo: view.leadingAnchor),
            tabBar.trailingAnchor.constraint(equalTo: view.trailingAnchor),
            // UIKit positions the tab items relative to their own safe area.
            tabBar.bottomAnchor.constraint(equalTo: view.bottomAnchor),
        ])
        appController.didMove(toParent: self)

        for edge: UIRectEdge in [.left, .right] {
            let gesture = UIScreenEdgePanGestureRecognizer(target: self, action: #selector(stepHistory))
            gesture.edges = edge
            gesture.delegate = self
            appView.addGestureRecognizer(gesture)
        }
    }

    override func viewDidLayoutSubviews() {
        super.viewDidLayoutSubviews()
        // The page runs under the bar: grow the web view's bottom safe area by the bar's height, so the page's
        // env(safe-area-inset-bottom) padding keeps its last row clear of the bar.
        let covered = max(0, tabBar.frame.height - view.safeAreaInsets.bottom)
        if appController.additionalSafeAreaInsets.bottom != covered {
            appController.additionalSafeAreaInsets.bottom = covered
        }
    }

    func gestureRecognizerShouldBegin(_ gestureRecognizer: UIGestureRecognizer) -> Bool {
        guard let gesture = gestureRecognizer as? UIScreenEdgePanGestureRecognizer else { return true }
        let velocity = gesture.velocity(in: view)
        let inward = gesture.edges == .left ? velocity.x : -velocity.x
        return inward > abs(velocity.y)
    }

    @objc private func stepHistory(_ gesture: UIScreenEdgePanGestureRecognizer) {
        guard gesture.state == .ended else { return }
        let sign: CGFloat = gesture.edges == .left ? 1 : -1
        guard gesture.translation(in: view).x * sign >= 55 || gesture.velocity(in: view).x * sign >= 500 else { return }
        let step = gesture.edges == .left ? -1 : 1
        appController.webView?.evaluateJavaScript("window.stepCompanionHistory?.(\(step))") { [weak self] result, _ in
            guard let self, let tab = result as? String,
                  let index = self.tabs.firstIndex(where: { $0.2 == tab }) else { return }
            self.tabBar.selectedItem = self.tabBar.items?[index]
        }
    }

    /// The page changed tab itself; move the selection without sending the event back.
    func select(tab: String) {
        guard let index = tabs.firstIndex(where: { $0.2 == tab }) else { return }
        tabBar.selectedItem = tabBar.items?[index]
    }

    func revealTabBar() {
        guard tabBar.alpha == 0 else { return }
        UIView.animate(withDuration: UIAccessibility.isReduceMotionEnabled ? 0 : 0.35) { self.tabBar.alpha = 1 }
    }

    func tabBar(_ tabBar: UITabBar, didSelect item: UITabBarItem) {
        let tab = tabs[item.tag].2
        appController.bridge?.triggerWindowJSEvent(eventName: "companionTab", data: "{\"tab\":\"\(tab)\"}")
    }
}

private final class CompanionBridgeViewController: CAPBridgeViewController {
    override func capacitorDidLoad() {
        bridge?.registerPluginInstance(CompanionHotspot())
        bridge?.registerPluginInstance(CompanionTabs())
        bridge?.registerPluginInstance(CompanionDiscovery())
    }
}

/// Browses the local network for a parked comma's Companion announcement. The page checks each one's tag against the
/// saved pairing; this only passes the announcement's text record along.
@objc(CompanionDiscovery)
private final class CompanionDiscovery: CAPPlugin, CAPBridgedPlugin {
    let identifier = "CompanionDiscovery"
    let jsName = "CompanionDiscovery"
    let pluginMethods: [CAPPluginMethod] = [
        CAPPluginMethod(name: "start", returnType: CAPPluginReturnPromise),
        CAPPluginMethod(name: "stop", returnType: CAPPluginReturnPromise),
        CAPPluginMethod(name: "phoneName", returnType: CAPPluginReturnPromise),
    ]
    private var browser: NWBrowser?

    /// The name shown on the comma's Companion panel. iOS gives the name the person chose only to an app with the
    /// user-assigned-device-name entitlement; otherwise it is the model ("iPhone").
    @objc func phoneName(_ call: CAPPluginCall) {
        DispatchQueue.main.async { call.resolve(["name": UIDevice.current.name]) }
    }

    @objc func start(_ call: CAPPluginCall) {
        DispatchQueue.main.async { [weak self] in
            guard let self else { return call.resolve() }
            self.browser?.cancel()
            let browser = NWBrowser(for: .bonjourWithTXTRecord(type: "_bpcompanion._tcp", domain: "local."), using: NWParameters())
            browser.browseResultsChangedHandler = { [weak self] results, _ in
                for result in results {
                    guard case let .bonjour(record) = result.metadata else { continue }
                    var txt: [String: String] = [:]
                    for key in ["v", "n", "t", "a"] {
                        if let value = record[key] { txt[key] = value }
                    }
                    self?.notifyListeners("found", data: ["txt": txt])
                }
            }
            browser.start(queue: .main)
            self.browser = browser
            call.resolve()
        }
    }

    @objc func stop(_ call: CAPPluginCall) {
        DispatchQueue.main.async { [weak self] in
            self?.browser?.cancel()
            self?.browser = nil
            call.resolve()
        }
    }
}

@objc(CompanionTabs)
private final class CompanionTabs: CAPPlugin, CAPBridgedPlugin {
    let identifier = "CompanionTabs"
    let jsName = "CompanionTabs"
    let pluginMethods: [CAPPluginMethod] = [
        CAPPluginMethod(name: "select", returnType: CAPPluginReturnPromise),
        CAPPluginMethod(name: "reveal", returnType: CAPPluginReturnPromise),
    ]

    @objc func select(_ call: CAPPluginCall) {
        let tab = call.getString("tab") ?? ""
        DispatchQueue.main.async { [weak self] in
            (self?.bridge?.viewController?.parent as? CompanionTabController)?.select(tab: tab)
            call.resolve()
        }
    }

    /// The page's splash is leaving: bring in the tab bar.
    @objc func reveal(_ call: CAPPluginCall) {
        DispatchQueue.main.async { [weak self] in
            (self?.bridge?.viewController?.parent as? CompanionTabController)?.revealTabBar()
            call.resolve()
        }
    }
}

@objc(CompanionHotspot)
private final class CompanionHotspot: CAPPlugin, CAPBridgedPlugin {
    let identifier = "CompanionHotspot"
    let jsName = "CompanionHotspot"
    let pluginMethods: [CAPPluginMethod] = [
        CAPPluginMethod(name: "join", returnType: CAPPluginReturnPromise),
        CAPPluginMethod(name: "leave", returnType: CAPPluginReturnPromise),
    ]

    @objc func join(_ call: CAPPluginCall) {
        guard let ssid = validatedSSID(call),
              let password = call.getString("password"),
              password.range(of: "^[0-9a-f]{24}$", options: .regularExpression) != nil else {
            call.reject("Invalid comma hotspot credentials.")
            return
        }
        DispatchQueue.main.async {
            let configuration = NEHotspotConfiguration(ssid: ssid, passphrase: password, isWEP: false)
            configuration.joinOnce = true
            NEHotspotConfigurationManager.shared.apply(configuration) { error in
                guard let error = error as NSError? else {
                    call.resolve()
                    return
                }
                if error.domain == NEHotspotConfigurationErrorDomain {
                    switch NEHotspotConfigurationError(rawValue: error.code) {
                    case .alreadyAssociated:
                        call.resolve()
                        return
                    case .userDenied:
                        call.reject("Wi-Fi join declined. Tap Connect when you’re ready to try again.")
                        return
                    default:
                        break
                    }
                }
                call.reject("iOS could not join the comma hotspot. Check Wi-Fi in Settings and try again.")
            }
        }
    }

    @objc func leave(_ call: CAPPluginCall) {
        guard let ssid = validatedSSID(call) else {
            call.reject("Invalid comma hotspot name.")
            return
        }
        DispatchQueue.main.async {
            NEHotspotConfigurationManager.shared.removeConfiguration(forSSID: ssid)
            call.resolve()
        }
    }

    private func validatedSSID(_ call: CAPPluginCall) -> String? {
        guard let ssid = call.getString("ssid"),
              ssid.range(of: "^BluePilot-[0-9a-f]{8}$", options: .regularExpression) != nil else { return nil }
        return ssid
    }
}
