# Remote support

Remote Support lets a BluePilot developer log in to your comma for a while to help you, for example to read a vehicle
module or collect logs, without you setting up SSH keys or port forwarding. It uses [Tailscale](https://tailscale.com):
your comma joins the developer's private network for the session and leaves it when the session ends.

## For users

1. Park. Remote Support is not available while driving.
2. On a comma 3X, open **Settings → Remote Support** and tap **Start Remote Support**, then **Start**.
   On a comma four, open **Settings → BluePilot → remote support**, tap **start session** and slide **give full
   access**.
   The first time, the comma downloads Tailscale (about 38 MB) and checks it before use.
3. The comma sends a login link and its device ID to BluePilot support, and waits for a developer to approve it.
   If it can't send the link, it shows the link and a QR code instead: send the link, or a photo of the code, to the
   developer helping you, and don't open it yourself. **Anyone who approves that link can log in to your comma until
   the session ends**, so only send it to someone you trust.
4. Once they approve it, the screen shows **Connected**, the network it joined, whether anyone is logged in, and the
   time left.

The session ends when you tap **End Session**, when the car starts driving, when the comma restarts, or after 8 hours,
whichever comes first. Nothing about the session is kept: the comma leaves the developer's network at once.

## For developers giving support

The session joins your tailnet as an ephemeral node tagged `tag:support`, with Tailscale SSH on. Your tailnet policy
must define that tag and keep it locked down. A policy that does only that (replace the email with your login):

```jsonc
{
	"tagOwners": {
		"tag:support": ["you@example.com"],
	},
	"grants": [
		// your own devices may reach support devices on port 22 only
		{"src": ["you@example.com"], "dst": ["tag:support"], "ip": ["tcp:22"]},
		// no grant has tag:support as its source, so a support device can reach nothing
	],
	"ssh": [
		// Tailscale SSH as the comma user, re-checking your login in the browser every 12 hours
		{"action": "check", "checkPeriod": "12h", "src": ["you@example.com"], "dst": ["tag:support"], "users": ["comma"]},
	],
	"tests": [
		{"src": "you@example.com", "accept": ["tag:support:22"], "deny": ["tag:support:8088"]},
		{"src": "tag:support", "deny": ["tag:support:22"]},
	],
}
```

Login links reach you through `REPORT_DSN` in `session.py`: a GlitchTip (Sentry API) project used only for this,
with an alert that posts each new issue to a private channel. Each link is its own issue, titled
`Remote support request from bp-support-<dongle id>`, with the link as its culprit (the text under the title in a
Discord or Slack alert) and in its `link` tag. A fork with its own supporters
points `REPORT_DSN` at its own project, or leaves it empty so users always send the link by hand.

The DSN is public, as all client DSNs are, so anyone can post an event to that project. Only approve a link for a
user who has asked you for help, and check that the device name matches theirs.

To help someone:

1. Open the link (from the alert, or sent by the user) while signed in to Tailscale, and approve it. The device appears
   as `bp-support-<dongle id>`.
2. Connect with `ssh comma@bp-support-<dongle id>`. Copy files with `scp` as usual.
3. When you are done, ask them to tap **End Session**, or let it time out.

Each session is a new node with a new SSH host key under the same name. If `ssh` warns that the host key changed, remove
the old one with `ssh-keygen -R bp-support-<dongle id>`, or connect with `tailscale ssh`, which checks host keys
against your tailnet.

If the link fails with "requested tags [tag:support] are invalid or not permitted", your policy has no `tag:support`
or you are not one of its owners.

## How it works

- `bluepilot/system/remote_support/session.py`: the parameter, record and paths shared by the panel and the process.
- `remote_supportd.py` (`bp_remote_support`): runs only while parked and requested. It fetches Tailscale
  1.106.4 (static arm64, SHA-256 pinned in `session.py`) to `/data/bluepilot/remote_support/`, then starts `tailscaled`
  with `--state=mem:` on its own interface (`bpsupport0`) and socket, so a permanent Tailscale install on the device is
  left alone. `--netfilter-mode=off` is needed because the nf_tables `iptables` can't run on the comma's 4.9 kernel.
- Each new login link is POSTed once to `REPORT_DSN`'s store endpoint in the background (three tries), never logged.
  The panel shows "sending", "sent", or falls back to the link and QR code.
- `session_guard.sh` runs `tailscaled` as root in the `bp-remote-support` systemd unit with `RuntimeMaxSec` at the
  session's end, and stops it within a second if `bp_remote_support` dies, even from `SIGKILL`.
- `BPRemoteSupport` is cleared at every manager start and onroad transition, so a restart or a drive ends the session.
- Companion remote access (`bluepilot/system/companion_tailnet`) runs a second, persistent node in userspace mode
  as the openpilot user. It shares nothing with this one but, read-only, the binaries in
  `/data/bluepilot/remote_support/`, so keep `fetch_tailscale` writing a complete copy in one step (`os.replace`).
