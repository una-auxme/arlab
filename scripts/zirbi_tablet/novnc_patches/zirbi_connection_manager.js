import * as WebUtil from "./webutil.js";

export function startConnectionManager(UI) {

    const config = new URLSearchParams(location.search);

    const endpoints = {
        usb: {
            host: config.get("usb_host") || "10.78.33.26",
            port: 6080
        },
        wifi: {
            host: config.get("wifi_host") || "192.168.50.1",
            port: 6080
        }
    };

    let activeTransport = null;
    let checking = false;

    function setSetting(name, value) {
        WebUtil.setSetting(name, value);
        UI.updateSetting(name);
    }

    function connectTransport(transport) {
        const endpoint = endpoints[transport];

        activeTransport = transport;

        setSetting("host", endpoint.host);
        setSetting("port", endpoint.port);
        setSetting("resize", "scale");
        setSetting("encrypt", false);
        setSetting("path", "websockify");
        setSetting("reconnect", false);

        console.log("[ZIRBI] Connecting via:", transport);

        UI.connect();
    }

    function checkEndpoint(id) {
        return new Promise(resolve => {
            const endpoint = endpoints[id];
            const image = new Image();

            function finish(online) {
                clearTimeout(timeout);
                image.onload = null;
                image.onerror = null;
                resolve(online);
            }

            const timeout = setTimeout(
                () => finish(false), 2000
            );

            image.onload = () => finish(true);
            image.onerror = () => finish(false);

            image.src = "http://" + endpoint.host +
                ":" + endpoint.port +
                "/app/images/icons/novnc-ios-180.png?t=" +
                Date.now();
        });
    }

    async function reportReachability(usbOnline, wifiOnline) {

        const report = JSON.stringify({
            usb: usbOnline,
            wifi: wifiOnline
        });

        const candidates = [
            ...(usbOnline ? ["usb"] : []),
            ...(wifiOnline ? ["wifi"] : [])
        ];

        for (const id of candidates) {

            const controller = new AbortController();
            const timeout = setTimeout(
                () => controller.abort(), 1200
            );

            try {
                const response = await fetch(
                    "http://" + endpoints[id].host +
                    ":8084/client-status",
                    {
                        method: "POST",
                        headers: {
                            "Content-Type": "text/plain"
                        },
                        body: report,
                        signal: controller.signal,
                        cache: "no-store"
                    }
                );

                if (response.ok) return;

            } catch (error) {
                console.debug("[ZIRBI] Telemetry:", error);
            } finally {
                clearTimeout(timeout);
            }
        }
    }

    async function checkAll() {
        if (checking) return;

        checking = true;

        try {
            const [usbOnline, wifiOnline] = await Promise.all([
                checkEndpoint("usb"),
                checkEndpoint("wifi")
            ]);

            void reportReachability(usbOnline, wifiOnline);

            const transport = usbOnline ? "usb" :
                              wifiOnline ? "wifi" : null;

            if (transport !== activeTransport && UI.rfb) {
                UI.disconnect();
                return;
            }

            if (!transport) {
                activeTransport = null;

                UI.showStatus(
                    "ZIRBI: Waiting for connection..."
                );

                return;
            }

            if (!UI.rfb) {
                connectTransport(transport);
            }

        } catch (error) {
            console.error("[ZIRBI]", error);
            UI.showStatus("ZIRBI: " + error.message);

        } finally {
            checking = false;
        }
    }

    // Initial connection via the endpoint serving this page.
    try {
        const initialTransport = Object.keys(endpoints).find(
            id => endpoints[id].host === location.hostname &&
                  String(endpoints[id].port) === location.port
        );

        if (initialTransport) {
            connectTransport(initialTransport);
        } else {
            checkAll();
        }

    } catch (error) {
        console.error("[ZIRBI] Initial connection failed:", error);
        UI.showStatus("ZIRBI: " + error.message);
    }

    // Continue monitoring and prioritize USB over WiFi.
    setInterval(checkAll, 3000);
}
