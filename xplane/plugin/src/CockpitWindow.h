#pragma once

#include "Traffic.h"
#include "Udp.h"
#include "XPLMDisplay.h"
#include <deque>
#include <string>
#include <vector>

namespace Meridian {

class CockpitWindow {
    struct ButtonRect {
        int left = 0, top = 0, right = 0, bottom = 0;
        std::string action;
    };

    XPLMWindowID window = nullptr;
    OverlayState state;
    std::vector<ButtonRect> buttons;
    std::deque<std::string> pendingActions;

    static void DrawCB(XPLMWindowID inWindowID, void* inRefcon);
    static int ClickCB(XPLMWindowID inWindowID, int x, int y, XPLMMouseStatus inMouse, void* inRefcon);
    static int RightClickCB(XPLMWindowID, int, int, XPLMMouseStatus, void*) { return 1; }
    static void KeyCB(XPLMWindowID, char, XPLMKeyFlags, char, void*, int) {}
    static XPLMCursorStatus CursorCB(XPLMWindowID, int, int, void*) { return xplm_CursorArrow; }
    static int WheelCB(XPLMWindowID, int, int, int, int, void*) { return 1; }

    void Draw(XPLMWindowID id);
    int HandleClick(XPLMWindowID id, int x, int y, XPLMMouseStatus mouse);
public:
    void Init();
    void ApplyOverlay(const OverlayState& next);
    void Toggle();
    void SetVisible(bool show);
    bool IsVisible() const;
    void FlushActions(bool connected, Udp& udp, const sockaddr_in& peer);
    void Shutdown();
};

} // namespace Meridian
