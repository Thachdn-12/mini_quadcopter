# Web controller

Static browser application shared by Wi-Fi and BLE. No npm dependencies or build
step are required. Wi-Fi firmware embeds the HTML/JS/CSS and serves them at
`http://192.168.4.1`; BLE firmware requires hosting these files on HTTPS or
localhost in a browser with Web Bluetooth support.

If a phone joins the Wi-Fi AP but cannot open the page, use the explicit
`http://192.168.4.1/` URL and check `http://192.168.4.1/health`. See
[phone connection diagnostics](../docs/network-task.md#phone-cannot-load-the-page)
for the DHCP/HTTP logs and network settings to check.

For desktop BLE development, from the repository root:

```sh
python3 -m http.server 8080 --bind 127.0.0.1 --directory app_control
```

Open `http://localhost:8080`, select Bluetooth LE, click **Connect**, and enter the
configured pairing passkey when prompted. Arm becomes available when the PID worker is active, sensors/motor worker are
healthy and both joysticks have supplied a fresh zero demand. Explicit Arm is
followed by a new pilot packet before motor output. Gains are untuned bench
defaults; see [PID configuration and frame signs](../docs/pid-task.md).

The main screen fills the viewport with two joysticks, a top connection/mode bar
and a bottom action bar. Landscape is the primary phone layout; portrait keeps
both sticks and wraps the action bar into two rows. Device safe-area insets are
respected. Tap the gear to open the information drawer, or the connection badge
to open connection settings directly. Choose the transport and connect there,
then close the drawer to use the sticks. After connection, settings collapse so
the telemetry is easier to see; expand the connection row to disconnect.

Opening or closing the drawer resets both joysticks. Joystick input is paused
while it is open; telemetry and zero-demand heartbeats continue. The bottom
actions remain accessible. Close the drawer using its close button, Escape, or
by tapping outside it. Expanded health details are available inside the drawer.

The controller uses two Mode 2 joysticks:

| Stick | Horizontal | Vertical | On release |
| --- | --- | --- | --- |
| Left | Yaw rate, -180..180 degrees/s | Up increases throttle, 0..100% | Throttle and yaw return to zero |
| Right | Roll, -30..30 degrees | Up requests negative pitch, -30..30 degrees | Roll and pitch return to center |

Drag with the mouse or hold both sticks with two fingers. Touch-down does not
jump the setpoint; movement is relative to where the drag started. Each stick
tracks its own pointer, so releasing one leaves the other under control. A 4%
deadzone applies to yaw/roll/pitch; throttle starts at zero at the bottom.

Focus a stick and use arrow keys for keyboard input. Left up/down changes throttle
in 4% steps while held; horizontal arrows command yaw. Right arrows command
roll/pitch. Releasing an axis's keys resets that axis; Space/Escape resets both
sticks. Controls reset on pointer cancellation, lost capture, viewport resize or
stale telemetry. Hiding/leaving the page or losing window focus closes the link.
The initial Bluetooth device chooser/pairing prompt is exempt from focus loss.

Use **Reset both joysticks**, **Disarm / Clear fault** or **Emergency stop** as
needed. Disarm/stop also release captured pointers and reset both sticks. No gesture or reconnect bypasses the firmware's PID/arming gate.

For Wi-Fi, rebuild and reflash after changing HTML/JS/CSS, since assets are
embedded in the firmware. For BLE, reload the page served from HTTPS/localhost.

See [network task setup, protocol and limits](../docs/network-task.md).
