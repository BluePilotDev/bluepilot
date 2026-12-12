package dev.bluepilot.companion;

import android.content.Context;
import android.os.Build;
import android.provider.Settings;
import android.net.nsd.NsdManager;
import android.net.nsd.NsdServiceInfo;
import com.getcapacitor.JSObject;
import com.getcapacitor.Plugin;
import com.getcapacitor.PluginCall;
import com.getcapacitor.PluginMethod;
import com.getcapacitor.annotation.CapacitorPlugin;
import java.nio.charset.StandardCharsets;
import java.util.Map;

/**
 * Browses the local network for a parked comma's Companion announcement. The page checks each one's tag against the
 * saved pairing; this only passes the announcement's text record along.
 */
@CapacitorPlugin(name = "CompanionDiscovery")
public class CompanionDiscovery extends Plugin {
    private static final String SERVICE_TYPE = "_bpcompanion._tcp.";
    private NsdManager nsd;
    private NsdManager.DiscoveryListener discovery;

    @PluginMethod
    public synchronized void start(PluginCall call) {
        stopDiscovery();
        nsd = (NsdManager) getContext().getSystemService(Context.NSD_SERVICE);
        if (nsd == null) {
            call.resolve();
            return;
        }
        discovery = new NsdManager.DiscoveryListener() {
            @Override public void onDiscoveryStarted(String serviceType) {}
            @Override public void onDiscoveryStopped(String serviceType) {}
            @Override public void onStartDiscoveryFailed(String serviceType, int errorCode) {}
            @Override public void onStopDiscoveryFailed(String serviceType, int errorCode) {}
            @Override public void onServiceLost(NsdServiceInfo service) {}

            @Override
            @SuppressWarnings("deprecation") // registerServiceInfoCallback needs API 34; resolveService works on every version.
            public void onServiceFound(NsdServiceInfo service) {
                NsdManager manager = nsd;
                if (manager == null) return;
                manager.resolveService(service, new NsdManager.ResolveListener() {
                    @Override public void onResolveFailed(NsdServiceInfo info, int errorCode) {}

                    @Override
                    public void onServiceResolved(NsdServiceInfo info) {
                        JSObject txt = new JSObject();
                        for (Map.Entry<String, byte[]> entry : info.getAttributes().entrySet()) {
                            if (entry.getValue() != null) {
                                txt.put(entry.getKey(), new String(entry.getValue(), StandardCharsets.UTF_8));
                            }
                        }
                        JSObject event = new JSObject();
                        event.put("txt", txt);
                        notifyListeners("found", event);
                    }
                });
            }
        };
        try {
            nsd.discoverServices(SERVICE_TYPE, NsdManager.PROTOCOL_DNS_SD, discovery);
        } catch (IllegalArgumentException ignored) {
            discovery = null;
        }
        call.resolve();
    }

    @PluginMethod
    public synchronized void stop(PluginCall call) {
        stopDiscovery();
        call.resolve();
    }

    @Override
    protected synchronized void handleOnDestroy() {
        stopDiscovery();
    }

    private void stopDiscovery() {
        if (nsd != null && discovery != null) {
            try {
                nsd.stopServiceDiscovery(discovery);
            } catch (IllegalArgumentException ignored) {
                // Already stopped.
            }
        }
        discovery = null;
    }

    @PluginMethod
    public void phoneName(PluginCall call) {
        String name = Settings.Global.getString(getContext().getContentResolver(), Settings.Global.DEVICE_NAME);
        JSObject result = new JSObject();
        result.put("name", name == null || name.isEmpty() ? Build.MODEL : name);
        call.resolve(result);
    }
}
