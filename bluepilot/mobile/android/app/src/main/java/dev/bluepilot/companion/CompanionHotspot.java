package dev.bluepilot.companion;

import android.Manifest;
import android.content.pm.PackageManager;
import android.location.LocationManager;
import android.net.ConnectivityManager;
import android.net.Network;
import android.net.NetworkCapabilities;
import android.net.NetworkRequest;
import android.net.wifi.WifiManager;
import android.net.wifi.WifiNetworkSpecifier;
import android.os.Build;
import com.getcapacitor.JSObject;
import com.getcapacitor.Plugin;
import com.getcapacitor.PluginCall;
import com.getcapacitor.PluginMethod;
import com.getcapacitor.annotation.CapacitorPlugin;
import com.getcapacitor.annotation.Permission;
import com.getcapacitor.annotation.PermissionCallback;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.Proxy;
import java.net.URL;
import java.nio.charset.StandardCharsets;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import org.json.JSONException;
import org.json.JSONObject;

@CapacitorPlugin(name = "CompanionHotspot", permissions = {
    @Permission(alias = "nearbyWifi", strings = {Manifest.permission.NEARBY_WIFI_DEVICES}),
    @Permission(alias = "preciseLocation", strings = {Manifest.permission.ACCESS_COARSE_LOCATION, Manifest.permission.ACCESS_FINE_LOCATION})
})
public final class CompanionHotspot extends Plugin {
    private static final Pattern ORIGIN = Pattern.compile("http://172[.]29[.]165[.]1:([1-9][0-9]{0,4})");
    private static final int MAX_SEALED_BYTES = 16 * 1024 * 1024 + 28;
    private static final int JOIN_TIMEOUT = 45_000;
    private final ExecutorService io = Executors.newSingleThreadExecutor();
    private HotspotRequest current;

    @PluginMethod
    public void prepare(PluginCall call) {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.Q) {
            call.reject("Automatic hotspot join requires Android 10 or later. Use shared Wi-Fi on this phone.");
            return;
        }
        if (!permissionGranted()) {
            String alias = Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU ? "nearbyWifi" : "preciseLocation";
            requestPermissionForAlias(alias, call, "finishPreparation");
        } else {
            finishPreparation(call);
        }
    }

    @PermissionCallback
    private void finishPreparation(PluginCall call) {
        String error = readinessError();
        if (error == null) call.resolve();
        else call.reject(error);
    }

    private boolean permissionGranted() {
        String permission = Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU ?
            Manifest.permission.NEARBY_WIFI_DEVICES : Manifest.permission.ACCESS_FINE_LOCATION;
        return getContext().checkSelfPermission(permission) == PackageManager.PERMISSION_GRANTED;
    }

    private String readinessError() {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.Q) {
            return "Automatic hotspot join requires Android 10 or later.";
        }
        if (!permissionGranted()) {
            return Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU ?
                "Allow nearby Wi-Fi devices to connect to the comma hotspot." :
                "Allow precise location to use this Android version’s Wi-Fi join.";
        }
        WifiManager wifi = getContext().getApplicationContext().getSystemService(WifiManager.class);
        if (wifi == null || !wifi.isWifiEnabled()) return "Turn on Wi-Fi to join the comma hotspot.";
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.TIRAMISU) {
            LocationManager location = getContext().getSystemService(LocationManager.class);
            if (location != null && !location.isLocationEnabled()) {
                return "Turn on Location to use this Android version’s Wi-Fi join.";
            }
        }
        return null;
    }

    @PluginMethod
    public synchronized void join(PluginCall call) {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.Q) {
            call.reject("Automatic hotspot join requires Android 10 or later.");
            return;
        }
        String error = readinessError();
        if (error != null) {
            call.reject(error);
            return;
        }
        String ssid = call.getString("ssid", "");
        String password = call.getString("password", "");
        String address = call.getString("address", "");
        Matcher port = ORIGIN.matcher(address);
        if (!ssid.matches("BluePilot-[0-9a-f]{8}") || !password.matches("[0-9a-f]{24}") ||
            !port.matches() || Integer.parseInt(port.group(1)) > 65_535) {
            call.reject("Invalid comma hotspot credentials.");
            return;
        }
        if (current != null) {
            call.reject("A hotspot request is already active.");
            return;
        }
        ConnectivityManager manager = getContext().getSystemService(ConnectivityManager.class);
        if (manager == null) {
            call.reject("Android could not start a Wi-Fi connection.");
            return;
        }
        NetworkRequest request = new NetworkRequest.Builder()
            .addTransportType(NetworkCapabilities.TRANSPORT_WIFI)
            .removeCapability(NetworkCapabilities.NET_CAPABILITY_INTERNET)
            .setNetworkSpecifier(new WifiNetworkSpecifier.Builder().setSsid(ssid).setWpa2Passphrase(password).build())
            .build();
        HotspotRequest callback = new HotspotRequest(manager, ssid, address, call);
        current = callback;
        try {
            manager.requestNetwork(request, callback, JOIN_TIMEOUT);
        } catch (SecurityException | IllegalArgumentException errorStartingRequest) {
            closeRequest(callback, "Android could not request the comma hotspot. Check Wi-Fi permissions and keep Companion open.");
        }
    }

    @PluginMethod
    public synchronized void leave(PluginCall call) {
        if (current != null && current.ssid.equals(call.getString("ssid"))) {
            closeRequest(current, "The hotspot join was cancelled.");
        }
        call.resolve();
    }

    @PluginMethod
    public synchronized void bindCamera(PluginCall call) {
        String address = call.getString("address", "");
        if (current == null || !current.address.equals(address) || current.network == null) {
            rejectNetwork(call);
            return;
        }
        try {
            if (!current.cameraBound) {
                current.previousNetwork = current.manager.getBoundNetworkForProcess();
                if (!current.manager.bindProcessToNetwork(current.network)) {
                    rejectNetwork(call);
                    return;
                }
                current.cameraBound = true;
            }
            call.resolve();
        } catch (SecurityException error) {
            rejectNetwork(call);
        }
    }

    private synchronized void closeRequest(HotspotRequest request, String reason) {
        if (request != current) return;
        current = null;
        try {
            if (request.cameraBound) {
                Network bound = request.manager.getBoundNetworkForProcess();
                // WebRTC opens its own sockets. Restore the app's prior route when the camera ends.
                if ((bound == null || request.network.equals(bound)) && !request.manager.bindProcessToNetwork(request.previousNetwork)) {
                    request.manager.bindProcessToNetwork(null);
                }
            }
        } catch (SecurityException permissionChanged) {
            // The callback still needs to be released when Android revokes access.
        }
        try {
            request.manager.unregisterNetworkCallback(request);
        } catch (IllegalArgumentException alreadyReleased) {
            // Android also releases requests that time out.
        }
        if (request.joinCall != null) {
            request.joinCall.reject(reason);
            request.joinCall = null;
        }
    }

    private final class HotspotRequest extends ConnectivityManager.NetworkCallback {
        final ConnectivityManager manager;
        final String ssid;
        final String address;
        PluginCall joinCall;
        Network network;
        Network previousNetwork;
        boolean cameraBound;

        HotspotRequest(ConnectivityManager manager, String ssid, String address, PluginCall joinCall) {
            this.manager = manager;
            this.ssid = ssid;
            this.address = address;
            this.joinCall = joinCall;
        }

        @Override
        public void onAvailable(Network available) {
            synchronized (CompanionHotspot.this) {
                if (current != this) return;
                network = available;
                if (joinCall != null) {
                    joinCall.resolve();
                    joinCall = null;
                }
            }
        }

        @Override
        public void onUnavailable() {
            closeRequest(this, "The comma hotspot join was declined or Android could not find the network.");
        }

        @Override
        public void onLost(Network lost) {
            synchronized (CompanionHotspot.this) {
                if (current != this || !lost.equals(network)) return;
                closeRequest(this, "The comma hotspot disconnected.");
                notifyListeners("hotspotLost", new JSObject().put("ssid", ssid));
            }
        }
    }

    private synchronized Network networkFor(String address) {
        return current != null && current.address.equals(address) ? current.network : null;
    }

    @PluginMethod
    public void getProof(PluginCall call) {
        String address = call.getString("address", "");
        String nonce = call.getString("nonce", "");
        Network network = networkFor(address);
        if (network == null || !nonce.matches("[0-9a-f]{32}")) {
            rejectNetwork(call);
            return;
        }
        int timeout = Math.max(100, Math.min(2_000, call.getInt("timeout", 2_000)));
        io.execute(() -> {
            HttpURLConnection http = null;
            try {
                http = open(network, address + "/api/companion/proof?nonce=" + nonce, timeout);
                int status = http.getResponseCode();
                JSObject result = new JSObject().put("status", status);
                if (status == 200) {
                    try (InputStream input = http.getInputStream(); ByteArrayOutputStream bytes = new ByteArrayOutputStream()) {
                        copyLimited(input, bytes, 512);
                        JSONObject proof = new JSONObject(bytes.toString(StandardCharsets.UTF_8.name()));
                        result.put("data", new JSObject().put("proof", proof.getString("proof")));
                    }
                }
                call.resolve(result);
            } catch (IOException | JSONException | SecurityException error) {
                rejectNetwork(call);
            } finally {
                if (http != null) http.disconnect();
            }
        });
    }

    @PluginMethod
    public void download(PluginCall call) {
        String address = call.getString("address", "");
        String token = call.getString("token", "");
        String name = call.getString("cacheName", "");
        int readTimeout = Math.max(30_000, Math.min(95_000, call.getInt("readTimeout", 30_000)));
        Network network = networkFor(address);
        if (network == null) {
            rejectNetwork(call);
            return;
        }
        if (!token.matches("[A-Za-z0-9_-]{43}") || !name.matches("companion-[0-9a-f]{32}[.]sealed")) {
            call.reject("Invalid comma download request.");
            return;
        }
        File file = new File(getContext().getCacheDir(), name);
        io.execute(() -> downloadOnNetwork(call, network, address, token, file, readTimeout));
    }

    private void downloadOnNetwork(PluginCall call, Network network, String address, String token, File file, int readTimeout) {
        HttpURLConnection http = null;
        boolean created = false;
        boolean completed = false;
        try {
            http = open(network, address + "/api/companion/download", 30_000);
            http.setReadTimeout(readTimeout);
            http.setRequestProperty("Authorization", "Bearer " + token);
            int status = http.getResponseCode();
            if (status != 200) {
                call.reject("The comma could not provide the clip.", "OS-PLUG-FLTR-0010", new JSObject().put("httpStatus", status));
                return;
            }
            long expected = http.getContentLengthLong();
            if (expected > MAX_SEALED_BYTES || (expected >= 0 && expected <= 28)) {
                call.reject("Unexpected clip download length.");
                return;
            }
            created = file.createNewFile();
            if (!created) {
                call.reject("Could not create a temporary video file.");
                return;
            }
            int length;
            try (InputStream input = http.getInputStream(); FileOutputStream output = new FileOutputStream(file)) {
                length = copyLimited(input, output, MAX_SEALED_BYTES);
            }
            if (!network.equals(networkFor(address))) {
                rejectNetwork(call);
                return;
            }
            if (length <= 28 || (expected >= 0 && expected != length)) {
                call.reject("The clip download was incomplete.");
                return;
            }
            completed = true;
            call.resolve();
        } catch (IOException | SecurityException error) {
            rejectNetwork(call);
        } finally {
            if (http != null) http.disconnect();
            if (created && !completed) file.delete();
        }
    }

    private static HttpURLConnection open(Network network, String target, int timeout) throws IOException {
        HttpURLConnection http = (HttpURLConnection) network.openConnection(new URL(target), Proxy.NO_PROXY);
        http.setConnectTimeout(timeout);
        http.setReadTimeout(timeout);
        http.setInstanceFollowRedirects(false);
        http.setUseCaches(false);
        http.setRequestProperty("Accept-Encoding", "identity");
        return http;
    }

    private static int copyLimited(InputStream input, OutputStream output, int limit) throws IOException {
        byte[] buffer = new byte[16 * 1024];
        int total = 0;
        int length;
        while ((length = input.read(buffer)) != -1) {
            total += length;
            if (total > limit) throw new IOException("Media response is too large");
            output.write(buffer, 0, length);
        }
        return total;
    }

    private static void rejectNetwork(PluginCall call) {
        call.reject("The comma did not respond over its hotspot.", "OS-PLUG-FLTR-0008");
    }

    @Override
    protected synchronized void handleOnDestroy() {
        if (current != null) closeRequest(current, "The hotspot session ended.");
        io.shutdownNow();
    }
}
