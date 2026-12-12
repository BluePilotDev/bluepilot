package dev.bluepilot.companion;

import android.os.Bundle;
import android.view.View;
import androidx.annotation.IdRes;
import android.widget.RadioGroup;
import androidx.activity.OnBackPressedCallback;
import androidx.core.graphics.Insets;
import androidx.core.view.ViewCompat;
import androidx.core.view.WindowInsetsCompat;
import com.getcapacitor.BridgeActivity;

public class MainActivity extends BridgeActivity {
    private boolean restoringTab;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        registerPlugin(CompanionHotspot.class);
        registerPlugin(CompanionTabs.class);
        registerPlugin(CompanionDiscovery.class);
        super.onCreate(savedInstanceState);
        RadioGroup tabs = findViewById(R.id.companion_tabs);
        if (tabs == null || getBridge() == null) return;

        ViewCompat.setOnApplyWindowInsetsListener(tabs, (view, insets) -> {
            Insets bars = insets.getInsets(WindowInsetsCompat.Type.navigationBars() | WindowInsetsCompat.Type.displayCutout());
            view.setPadding(bars.left, 0, bars.right, bars.bottom);
            return insets;
        });
        tabs.check(R.id.companion_home);
        // Hidden while the page shows its splash; the page reveals it (revealTabs), or this does after 4 s.
        tabs.setVisibility(View.INVISIBLE);
        tabs.postDelayed(this::revealTabs, 4000);
        tabs.setOnCheckedChangeListener((group, selected) -> {
            if (restoringTab) return;
            String tab = selected == R.id.companion_routes ? "routes" :
                selected == R.id.companion_settings ? "settings" : selected == R.id.companion_device ? "device" :
                selected == R.id.companion_logs ? "logs" : "home";
            getBridge().triggerWindowJSEvent("companionTab", "{\"tab\":\"" + tab + "\"}");
        });
        getOnBackPressedDispatcher().addCallback(this, new OnBackPressedCallback(true) {
            @Override
            public void handleOnBackPressed() {
                getBridge().getWebView().evaluateJavascript("window.stepCompanionHistory?.(-1)", result -> {
                    int tab = tabId(result == null ? "" : result.replace("\"", ""));
                    if (tab == 0) {
                        setEnabled(false);
                        getOnBackPressedDispatcher().onBackPressed();
                        setEnabled(true);
                        return;
                    }
                    check(tab);
                });
            }
        });
    }

    void revealTabs() {
        RadioGroup tabs = findViewById(R.id.companion_tabs);
        if (tabs == null || tabs.getVisibility() == View.VISIBLE) return;
        tabs.setAlpha(0f);
        tabs.setVisibility(View.VISIBLE);
        tabs.animate().alpha(1f).setDuration(350);
    }

    /** The page changed tab itself; move the selection without sending the event back. */
    void selectTab(String tab) {
        int id = tabId(tab);
        if (id != 0) check(id);
    }

    private void check(@IdRes int id) {
        RadioGroup tabs = findViewById(R.id.companion_tabs);
        if (tabs == null || tabs.getCheckedRadioButtonId() == id) return;
        restoringTab = true;
        tabs.check(id);
        restoringTab = false;
    }

    @IdRes
    private static int tabId(String tab) {
        return switch (tab) {
            case "home" -> R.id.companion_home;
            case "device" -> R.id.companion_device;
            case "routes" -> R.id.companion_routes;
            case "logs" -> R.id.companion_logs;
            case "settings" -> R.id.companion_settings;
            default -> 0;
        };
    }
}
