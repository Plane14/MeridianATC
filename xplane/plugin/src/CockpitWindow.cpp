#include "CockpitWindow.h"
#include "XPLMGraphics.h"
#include <algorithm>
#include <cmath>

namespace Meridian {

void CockpitWindow::DrawCB(XPLMWindowID inWindowID, void* inRefcon) {
    if (auto* self = static_cast<CockpitWindow*>(inRefcon)) self->Draw(inWindowID);
}

int CockpitWindow::ClickCB(XPLMWindowID inWindowID, int x, int y,
                           XPLMMouseStatus inMouse, void* inRefcon) {
    if (auto* self = static_cast<CockpitWindow*>(inRefcon))
        return self->HandleClick(inWindowID, x, y, inMouse);
    return 1;
}

void CockpitWindow::Init() {
    if (window) return;
    int left = 100, top = 700, right = 900, bottom = 100;
    XPLMGetScreenBoundsGlobal(&left, &top, &right, &bottom);

    const int width = 390;
    const int height = 270;
    XPLMCreateWindow_t params{};
    params.structSize = sizeof(params);
    params.left = left + 40;
    params.top = top - 80;
    params.right = params.left + width;
    params.bottom = params.top - height;
    params.visible = 0; // Opened explicitly via command, menu, or overlay packet
    params.drawWindowFunc = DrawCB;
    params.handleMouseClickFunc = ClickCB;
    params.handleKeyFunc = KeyCB;
    params.handleCursorFunc = CursorCB;
    params.handleMouseWheelFunc = WheelCB;
    params.handleRightClickFunc = RightClickCB;
    params.refcon = this;
    params.decorateAsFloatingWindow = xplm_WindowDecorationRoundRectangle;
    params.layer = xplm_WindowLayerFloatingWindows;
    window = XPLMCreateWindowEx(&params);
    if (window) {
        XPLMSetWindowTitle(window, "MeridianATC Radio");
        XPLMSetWindowResizingLimits(window, 300, 180, 640, 520);
    }
    state.title = "MeridianATC";
    state.status = "Waiting for MeridianATC engine...";
    state.actions = {"Ready for departure", "Say again"};
}

void CockpitWindow::ApplyOverlay(const OverlayState& next) {
    state.title = next.title.empty() ? "MeridianATC" : next.title;
    state.freq = next.freq;
    state.station = next.station;
    state.status = next.status;
    state.lines = next.lines;
    state.actions = next.actions;
    if (window && !state.title.empty()) {
        XPLMSetWindowTitle(window, state.title.c_str());
    }
    if (next.hasShow) SetVisible(next.show);
}

void CockpitWindow::Toggle() {
    SetVisible(!IsVisible());
}

void CockpitWindow::SetVisible(bool show) {
    if (window) XPLMSetWindowIsVisible(window, show ? 1 : 0);
}

bool CockpitWindow::IsVisible() const {
    return window && XPLMGetWindowIsVisible(window) != 0;
}

void CockpitWindow::Draw(XPLMWindowID id) {
    int l = 0, t = 0, r = 0, b = 0;
    XPLMGetWindowGeometry(id, &l, &t, &r, &b);
    XPLMDrawTranslucentDarkBox(l + 4, t - 4, r - 4, b + 4);

    float white[] = {0.95f, 0.96f, 0.98f};
    float cyan[] = {0.35f, 0.85f, 0.95f};
    float amber[] = {0.98f, 0.75f, 0.25f};
    float muted[] = {0.72f, 0.76f, 0.82f};

    int y = t - 22;
    int wrap = std::max(120, r - l - 24);
    const std::string header = (!state.freq.empty() ? state.freq + "  " : "") +
        (!state.station.empty() ? state.station : state.title);
    auto wrappedRows = [wrap](const std::string& text) -> int {
        if (text.empty()) return 1;
        const float width = XPLMMeasureString(xplmFont_Proportional, text.c_str(),
                                              static_cast<int>(text.size()));
        return std::max(1, static_cast<int>(std::ceil(width / static_cast<float>(wrap))));
    };
    XPLMDrawString(cyan, l + 12, y, const_cast<char*>(header.c_str()), &wrap, xplmFont_Proportional);

    y -= 14 * wrappedRows(header) + 6;
    if (!state.status.empty()) {
        XPLMDrawString(amber, l + 12, y, const_cast<char*>(state.status.c_str()), &wrap, xplmFont_Proportional);
        y -= 14 * wrappedRows(state.status) + 6;
    }

    const int buttonsBandBottom = b + 38;
    const size_t maxLines = 8;
    const size_t start = state.lines.size() > maxLines ? state.lines.size() - maxLines : 0;
    for (size_t i = start; i < state.lines.size() && y > buttonsBandBottom + 14; ++i) {
        XPLMDrawString(muted, l + 12, y, const_cast<char*>(state.lines[i].c_str()),
                       &wrap, xplmFont_Proportional);
        y -= 14 * wrappedRows(state.lines[i]) + 4;
    }

    buttons.clear();
    if (!state.actions.empty()) {
        int bx = l + 12;
        const int bTop = b + 30;
        const int bBottom = b + 10;
        for (const auto& act : state.actions) {
            const float textW = XPLMMeasureString(xplmFont_Proportional, act.c_str(),
                                                  static_cast<int>(act.size()));
            const int bw = static_cast<int>(textW) + 18;
            if (bx + bw > r - 10) break;
            XPLMDrawTranslucentDarkBox(bx, bTop, bx + bw, bBottom);
            XPLMDrawString(white, bx + 9, bBottom + 6,
                           const_cast<char*>(act.c_str()), nullptr, xplmFont_Proportional);
            buttons.push_back({bx, bTop, bx + bw, bBottom, act});
            bx += bw + 8;
        }
    }
}

int CockpitWindow::HandleClick(XPLMWindowID, int x, int y, XPLMMouseStatus mouse) {
    if (mouse != xplm_MouseUp) return 1;
    for (const auto& btn : buttons) {
        if (x >= btn.left && x <= btn.right && y >= btn.bottom && y <= btn.top) {
            if (pendingActions.size() < 16) pendingActions.push_back(btn.action);
            break;
        }
    }
    return 1;
}

void CockpitWindow::FlushActions(bool connected, Udp& udp, const sockaddr_in& peer) {
    if (!connected) {
        // Discard clicks made while disconnected so stale actions never fire on reconnect.
        pendingActions.clear();
        return;
    }
    while (!pendingActions.empty()) {
        Json msg = {{"v", 2}, {"t", "overlay_action"}, {"action", pendingActions.front()}};
        udp.Send(msg.dump(), peer);
        pendingActions.pop_front();
    }
}

void CockpitWindow::Shutdown() {
    if (window) {
        XPLMDestroyWindow(window);
        window = nullptr;
    }
    buttons.clear();
    pendingActions.clear();
    state = OverlayState{};
}

} // namespace Meridian
