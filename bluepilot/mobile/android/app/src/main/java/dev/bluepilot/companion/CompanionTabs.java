package dev.bluepilot.companion;

import com.getcapacitor.Plugin;
import com.getcapacitor.PluginCall;
import com.getcapacitor.PluginMethod;
import com.getcapacitor.annotation.CapacitorPlugin;

/** Moves the native tab selection when the page changes tab itself (a Home shortcut, a link). */
@CapacitorPlugin(name = "CompanionTabs")
public class CompanionTabs extends Plugin {
    @PluginMethod
    public void select(PluginCall call) {
        String tab = call.getString("tab", "");
        getActivity().runOnUiThread(() -> {
            if (getActivity() instanceof MainActivity activity) activity.selectTab(tab);
            call.resolve();
        });
    }

    /** The page's splash is leaving: bring in the tab bar. */
    @PluginMethod
    public void reveal(PluginCall call) {
        getActivity().runOnUiThread(() -> {
            if (getActivity() instanceof MainActivity activity) activity.revealTabs();
            call.resolve();
        });
    }
}
