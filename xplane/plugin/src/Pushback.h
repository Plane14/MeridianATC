#pragma once

namespace Meridian {

// Plugin-side pushback: X-Plane 12.4's native tug service never attaches
// (probed in pristine boots) and BetterPushback v0.48 never starts in this
// beta, so the push is executed here -- the plane's path override engaged,
// position written every frame along the brief. The backend measures the
// displacement from its own telemetry and sends pushback_stop at the end
// of the brief; the timeout is only the safety for a backend that dies
// mid-push.
void PushbackStart(bool noseLeft, bool noseRight, double targetHeading = -1.0,
                   bool nativeGrace = true);
void PushbackStop();
void PushbackShutdown();
void PushbackTick(double now, double dt);
bool PushbackActive();

} // namespace Meridian
