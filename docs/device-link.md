# Device Link: Shared Status And Commands

What the OSSM, the M5 remote and WebSocket apps (the live viewer, OSSM Streaming Tools) agree on:
which machine this is, what it is doing, who operates it, and which commands are too old to obey.
The OSSM decides all of it. Clients show what it reports and never guess.

ESP-NOW, BLE and WebSocket protocol 2 stay as they are. Everything here is an addition that is
only used when both sides say they support it. Example messages for the tests of all three
projects are in [`device-link/`](device-link): `frames.txt` (ESP-NOW) and `messages.json`
(WebSocket). The M5 remote and OSSM Streaming Tools keep copies; change them here first.

## Three Things, Kept Apart

| | Values | Who knows |
|---|---|---|
| **Connection** | `direct`, `home_wifi`, `reconnecting`, `offline` | The client itself |
| **Machine** | `ready`, `homing`, `active`, `paused`, `fault`, and `unknown` | The OSSM; `unknown` is the client's word for "no recent status" |
| **Operator** | `free`, `m5`, `ble`, `viewer`, `ost`, `app`, and whether that is you | The OSSM |

A client shows `unknown` when its last status is older than **3 seconds**, and also right after
connecting until the first one arrives. It never keeps showing the previous state as if it were current.

### Machine State

The first line that applies:

| Code | Name | When |
|---|---|---|
| 5 | `fault` | A fault is raised, or the last homing failed |
| 2 | `homing` | The engine or the motion controller is homing |
| 3 | `active` | A pattern plays, manual control holds the rod, or the rod still moves or brakes |
| 4 | `paused` | A pattern is paused **and** the rod stands still |
| 1 | `ready` | Anything else: the machine stands still and can start (it may home first) |

0 is `unknown`; the OSSM never sends it. So `paused` and `ready` are confirmed standstill;
`moving` says whether the rod moves at this moment.

### Fault

| Code | Name |
|---|---|
| 0 | none (`null`) |
| 1 | `motor_unresponsive` |
| 2 | `motor_power_cycle` |
| 3 | `board_setup` |
| 4 | `tracking` |
| 5 | `homing_failed` |

### Operator

| Code | Name | |
|---|---|---|
| 0 | `free` | Nobody |
| 1 | `m5` | An M5 remote (ESP-NOW) |
| 2 | `ble` | A Bluetooth remote |
| 3 | `viewer` | The live viewer |
| 4 | `ost` | OSSM Streaming Tools |
| 5 | `app` | Another WebSocket client |

The operator is whoever last gave an accepted command that starts the machine or changes how it
moves. Stop and pause never make someone the operator. When that client is gone, or releases
control, the WebSocket client in control (if any) is the operator, else nobody. A client with an
unknown code or name shows it as another app.

### One Operator

The same rules for M5 remotes, Bluetooth, the live viewer and apps. Being connected changes nothing.

- **Stopping is for everyone**, connected in whatever way, whoever operates and also while someone takes over.
- **While the machine moves or homes** only its operator changes anything: another one's start, settings, pattern, Torque
  and manual moves get `not_in_control`. Who has no answer to read (36-byte packets) is ignored.
- **While it stands still** the operator stays the operator. A client with the feature `take_over` asks to
  [take over](#taking-over). An older one cannot ask: its next start or setting takes over, as before.
- **Nobody operates**: the first one that does something.

The operator is gone after 10 s without an M5 remote (5 s between its heartbeats), 2 s without a WebSocket client, or at once when
its connection closes. Then the machine **pauses**, and nobody operates. When someone goes who only watched, the
machine goes on. A client that comes back sees what the machine does; moving needs a new start.

### Taking Over

1. The machine pauses, and does nothing for anyone until it stands still. A command of the previous operator that is still on its way is refused.
2. The control of the previous operator ends, also the [consent](#asking-for-control) of an app.
3. The new operator has it. Nothing starts: that takes a new start.

When the machine does not stand still within 2 seconds, or someone stops it before that, nobody took over. The machine is
paused all the same.

### Results

| Code | Name | |
|---|---|---|
| 0 | `ok` | |
| 1 | `stale_session` | From before a restart or a lost connection: not applied |
| 2 | `rejected` | The machine can not do this now |
| 3 | `invalid` | Unknown pattern, or a value that is not a number |
| 4 | `unsupported` | This firmware does not know the command |
| 5 | `fault` | Not while there is a fault that needs a restart |
| 6 | `not_in_control` | [Someone else operates](#one-operator), or a WebSocket client without control |
| 7 | `not_paired` | Needs a [proof](#proof) that the remote knows the access key |

### Features

| Bit | Name | |
|---|---|---|
| 0 | `machine` | The machine status of this page |
| 1 | `operator` | Reports the operator |
| 2 | `ordered` | ESP-NOW commands with a session and counter |
| 3 | `manual` | Manual control (`move`) |
| 4 | `torque` | Torque switch |
| 5 | `wifi_setup` | ESP-NOW only: the WiFi commands and fields of [Setting Up The WiFi](#setting-up-the-wifi) |
| 6 | `pairing` | [Pairing Apps](#pairing-apps): apps with a key of their own, confirmed on the remote |
| 7 | `take_over` | [One operator](#one-operator) over all clients. In a hello: this remote asks before it [takes over](#taking-over) |
| 8 | `name` | The machine can have a [name of its own](#identity): it is in the status, and command 51 changes it |

Unknown bits and names are ignored.

### Identity

The device ID is the chip's factory MAC address, 12 lowercase hex digits. It survives updates and
erasing the flash. The name is `OSSM ` and the last four digits in capitals: `OSSM 42AB`. An ID
tells machines apart; it does not prove who sent it.

With the feature `name` the user can give the machine a name of its own: 1 to 20 printable ASCII characters
without `"` and `\`, and without spaces around it. The OSSM stores it, so it survives a restart and an update, and every client shows the
same. An empty name brings the usual one back. Where the user chooses between machines, a client shows the four characters next to it
(`Bedroom · 42AB`): two machines can have the same name. Everybody on the same WiFi can read it. The host names stay
`ossm.local` and `ossm-42ab.local`, and the mDNS service keeps the usual name.

`boot` is a random number, new at every start of the machine. Another `boot` means the machine restarted.

## ESP-NOW

All numbers are little endian. The 36-byte packet of the original protocol stays; no frame here
may be 36 bytes long. A receiver accepts a frame that is **longer** than it knows and ignores the
rest, and ignores another magic, version or kind.

### Who May Send These Frames

- The OSSM's 36-byte heartbeat has command 30 (as before) and now `value` = 1: it knows this page.
- A remote sends these frames only after such a heartbeat. OSSM-Stroke would misread them.
- The OSSM sends status frames only to remotes that sent it a hello. Older remotes would misread them.

### Header

| Offset | Type | |
|---|---|---|
| 0 | 4 bytes | `OSSM` |
| 4 | u8 | Version, 1 |
| 5 | u8 | Kind: 1 hello, 2 command, 3 status, 4 [request](#request-68-bytes-ossm-to-remote), 5 [app](#app-68-bytes-ossm-to-remote) |
| 6 | u16 | Features of the sender (0 in a command) |

### Hello (12 bytes, remote to OSSM)

| Offset | Type | |
|---|---|---|
| 8 | u32 | Nonce, not 0 |

The remote picks a new random nonce when it starts and every time it lost the machine, and repeats
the hello every second until a status echoes the nonce. Then once with every heartbeat (5 s). A
hello also counts as a heartbeat.

The OSSM answers with a status right away. A nonce it does not have for this remote starts a **new
session** with the command counter at 0. The same nonce keeps the session. A remote silent for
10 s loses its session.

### Command (24 bytes, 40 with a proof, or 64 with a name, remote to OSSM)

| Offset | Type | |
|---|---|---|
| 8 | u32 | Session from the last status |
| 12 | u32 | Counter, 1 for the first command of a session, then one more each time |
| 16 | i32 | Command, the numbers of the 36-byte protocol |
| 20 | f32 | Value, as in the 36-byte protocol |
| 24 | 16 bytes | Only for some WiFi commands and those of [Pairing Apps](#pairing-apps): the [proof](#proof) |
| 40 | 24 bytes | Only for 51: the [name](#identity), filled up with zeros; all zeros for the usual one |

- `Off` (10) is **always** carried out, whatever the session or counter: a late stop is safe. With
  an old session it is answered with a normal status, without a new `ack`.
- `Off` never waits. It also ends the homing itself: the motor is switched off, and the next `On` homes again. It ends every start from before it. After an
  `Off` the machine only moves again after a new `On`.
- Another session: not applied, answered with a status with result `stale_session`. If the OSSM has
  no session for the remote, that status has nonce 0 and session 0; the remote then sends a hello.
- A counter that is not above the last one: ignored, it was overtaken or came twice.
- Else applied, and the counter remembered, also when the result is not `ok`.
- 50 takes over, see [Taking Over](#taking-over). The answer comes when it is done: `ok`, or `rejected` when it did
  not work. `ok` at once when this remote operates already or nobody does. Only with the feature `take_over`.
- 51 [renames](#identity) the machine, only with the feature `name`. It changes nothing about how the machine moves, so it works at any
  moment and for a remote that does not operate. A name that is not allowed is `invalid`. The bytes of the [proof](#proof) are always there; they
  count in the same cases as for the WiFi commands, else they can be zeros.
- `On` (11) while the machine is `active` or `homing` changes nothing and is `ok`. With the fault
  `homing_failed` it homes again; with any other fault its result is `fault`.
- Only `On` starts the machine. Choosing a pattern changes over while one plays; otherwise it is
  what the next `On` starts, and what `pattern` in the status then says, also while another is paused.

The OSSM answers every command with a status. The 36-byte commands keep working for older remotes;
the 36-byte `On`/`Off` acks go only to remotes without a session. There is room for 4 sessions: a
fifth remote gets the "no session" status, and keeps to one hello per second.

### Status (56 bytes, or 80 with a name, OSSM to remote)

| Offset | Type | |
|---|---|---|
| 8 | 6 bytes | Device ID |
| 14 | u8 | Machine state |
| 15 | u8 | Fault |
| 16 | u32 | Boot |
| 20 | u32 | Nonce of this remote's hello |
| 24 | u32 | Session of this remote |
| 28 | u32 | Sequence number, one more with every status to this remote |
| 32 | u32 | Counter of the last command handled in this session |
| 36 | u8 | Result of that command |
| 37 | u8 | Operator |
| 38 | u16 | Flags: 1 moving, 2 homed, 4 the operator is **this** remote, 8 Torque on, 16 on the home WiFi (it has an address), 32 Bluetooth is on, 64 it wants to be on the home WiFi |
| 40 | u8 | Pattern (engine index) that plays, is paused, or that `On` would start |
| 41 | u8 | Radio channel of the OSSM, 0 when it does not say |
| 42 | u16 | [Network tag](#network-tag), 0 for none |
| 44 | u16 | Max speed, mm/s |
| 46 | u16 | Usable travel, 0.1 mm |
| 48 | u16 | Speed, 0.1 mm/s |
| 50 | u16 | Depth, 0.1 mm |
| 52 | u16 | Stroke, 0.1 mm |
| 54 | i16 | Sensation, -1000 to 1000 |
| 56 | 24 bytes | With the feature `name`: the [name of its own](#identity), filled up with zeros; all zeros when it has none |

Sent to every remote with a session: when anything in it changes (at most 10 per second), and at
least every second. The remote ignores a status with another nonce, except the "no session" one
above, and one whose sequence number is not newer in the same session.

### Setting Up The WiFi

With the feature `wifi_setup`. The WiFi password never goes over ESP-NOW: it is written over the
encrypted Bluetooth service ([`websocket-telemetry.md`](websocket-telemetry.md#from-the-m5-remote)).
These commands make that possible at any moment, without switching the machine off and on.

| Command | Name | |
|---|---|---|
| 40 | WiFi setup | Get ready for new settings: Bluetooth on, on channel 1, not on the home WiFi |
| 41 | Use direct | Work without WiFi on channel 1, and **remember** the network |
| 42 | Use home WiFi | Join the remembered network |
| 43 | Forget WiFi | Work without WiFi and erase the network |

- Only as a device link command (a 36-byte packet with these numbers is ignored), and only while the
  machine stands still: `ready`, `paused`, or `fault` without movement. Otherwise `rejected`.
- The status that answers comes first, the change right after it. Follow the flags to see it happen.
- 40 is `ok` without a change while Bluetooth is on and the settings are open already. While the machine
  is on the home WiFi, Bluetooth is off and cannot be started next to it: the machine then
  **restarts** into the setup (another `boot`, flag 32 on, flag 64 off).
- The setup ends by itself: 3 minutes after the last 40 or refused network it restarts on the network it had.
  42 ends it at once.
- 42 is `rejected` when no network is remembered.

New settings over Bluetooth are a **trial**: the machine joins that network and only stores it once it
has an address. If that does not work within 40 seconds it reports `home:unavailable` for 3
seconds and goes back to what it did before. What is in the flash is always a complete choice: a power cut
during a trial brings back the previous one. After success it restarts once more, without
Bluetooth, as soon as the motor is off.

#### Proof

Whoever opens the setup can read the access key over Bluetooth. So while the setup is locked (the machine uses its home
WiFi, more than 2 minutes after it was switched on) 40, 41, 43 and 51 need the 16 bytes from 24:

`HMAC-SHA256(access key, "ossm-link" || device ID (6 bytes) || bytes 8 to 23 of the frame)`, the first 16 bytes. For 51 the 24 bytes of the name follow after byte 23.

Without a correct one the result is `not_paired`. A remote that does not have the key asks the user to switch the
machine off and on: being there is the proof then. Session and counter are part of it, so a
recorded frame is worth nothing.

#### Network Tag

Tells whether the OSSM means the same network name without sending it: CRC-16/CCITT-FALSE
(polynomial 0x1021, start 0xFFFF) of the SSID bytes, and 1 when that gives 0. It is the network the machine is trying,
uses, or remembers.

#### Bluetooth Address

The remote must give the password to **this** machine, not to the nearest one. The random static address
is the device ID, with the two highest bits of the first byte set and the last byte XOR the number of the service layout.
That number stays below 4: the IDs of two chips never differ in only those bits.
Compare everything else.

### Pairing Apps

With the feature `pairing`. An app on the home WiFi (OSSM Streaming Tools) gets a key of its own after the user
compared a code and allowed it on the remote. How the app and the OSSM agree on that key is under
[Pairing Over The WebSocket](#pairing-over-the-websocket). The remote plays no part in the cryptography: it shows what the
OSSM tells it and answers.

All of these commands need a [proof](#proof), always. A remote without the access key gets `not_paired`; it reads the
key when it sets up the WiFi again.

| Command | Name | Value | |
|---|---|---|---|
| 44 | Pairing | 1 or 0 | Opens the window for one app, for 2 minutes, or closes it |
| 45 | Allow | Request number | Only while that request waits, else `invalid` |
| 46 | Refuse | Request number | The same |
| 47 | Forget app | App number | It is out at once: its connection closes and its key is worth nothing. `invalid` when there is no such app |
| 48 | New access key | | A new shared access key and control code, and then as 40. `rejected` in a build with a fixed key |
| 49 | Tell app | Place, from 0 | Answered with an [app](#app-68-bytes-ossm-to-remote) frame after the status |

- 44 with 1, 48, and 45 for a new app are `rejected` unless the machine stands still: they write to the flash. The others
  work at any moment.
- One request at a time, for **60 seconds**. The window takes **one** attempt: refused, expired or given up, it closes, and the
  user opens it again. So nobody gets to try codes until one fits.
- The OSSM remembers 8 apps. A new pairing of an app it knows replaces the old one.
- 48 leaves the paired apps as they are, and ends everything that still uses the old shared key: links and QR codes of the live
  viewer, and apps where it was typed. Other remotes set up the WiFi again.

#### Request (68 bytes, OSSM to remote)

| Offset | Type | |
|---|---|---|
| 8 | u32 | Session of this remote |
| 12 | u32 | Sequence number, one more with every request or app frame of this session |
| 16 | u32 | Request number (1 to 16777215), 0 when none waits |
| 20 | u32 | The code to compare, 0 to 999999, shown as `481 205`; 0 for control |
| 24 | u8 | What it asks: 1 pair a new app, 2 control for an app it knows |
| 25 | u8 | Seconds left for the answer |
| 26 | u8 | Seconds left of the window, 0 when it is closed |
| 27 | u8 | What came of the last request: 0 nothing yet, 1 allowed, 2 refused, 3 expired, 4 the app gave up |
| 28 | 24 bytes | Name of the app, printable ASCII, filled up with zeros |
| 52 | 16 bytes | Proof |

Only to remotes whose hello has the `pairing` feature. While the window is open or a request waits: when it changes, and every half
second; after that a few times more, so that a lost one does no harm.

#### App (68 bytes, OSSM to remote)

| Offset | Type | |
|---|---|---|
| 8 | u32 | Session of this remote |
| 12 | u32 | Sequence number, see above |
| 16 | u32 | App number (1 to 16777215), 0 when there is none at this place |
| 20 | u8 | Place, as asked |
| 21 | u8 | How many apps there are |
| 22 | u8 | Flags: 1 connected now, 2 may control until the machine restarts |
| 23 | u8 | 0 |
| 24 | u32 | Minutes since it was last connected, 0xFFFFFFFF when not since the machine started |
| 28 | 24 bytes | Name |
| 52 | 16 bytes | Proof |

The proof of both: the first 16 bytes of `HMAC-SHA256(access key, "ossm-note" || device ID (6 bytes) || kind (1 byte) || bytes 8 to 51)`.
The remote ignores a frame with another session, a sequence number that is not newer, or a wrong proof: nobody else can put a
request on its screen.

What the remote shows: the name, the code, and that the user allows it only when the app shows the **same** code. Allowing takes
a press that was made after the request appeared.

### Finding The Channel

The OSSM is on channel 1, or on that of its access point. In a mesh one name has several access
points, each on its own channel, so the remote and the OSSM can be on the same WiFi without hearing each other.

- **The remote follows.** ESP-NOW works on one channel at a time, and a station is tied to that of its access
  point: the remote leaves its access point, looks for the OSSM, and joins an access point of that network
  on the OSSM's channel. If there is none in range it stays on that channel without WiFi.
- A remote that does not hear the OSSM asks on every channel: a hello, or without a session yet a
  36-byte heartbeat with `value` 1 to the OSSM it knows. Only a remote that knows none sends it to the broadcast
  address: others would take it for one of their remotes. The OSSM answers **all of these at once**, also to a
  remote it knows.
- ESP-NOW can be heard on a neighbouring channel. The channel in the status is the right one.
- When its WiFi is gone the OSSM works on channel 1 after about 30 seconds, with flag 64 on and flag 16 off. It tries
  the network again every 2 minutes while it stands still.
- The remote only says it is connected after an answer from the device ID it knows.

### What The Remote Does

- On a new session it **takes over** the machine's pattern and settings and clears its encoders.
  It never sends its own, and never starts the machine by itself.
- It follows later changes too, except a setting being dragged, or one it just changed: until the
  status confirms that command, for at most 1 second.
- While the state is `unknown` or there is no session, turning a knob changes nothing.
- When someone else operates and the OSSM has `take_over`: turning a knob changes nothing and says who does. Stop works as
  always. Start asks whether to take over (50), and after that the user presses Start once more.
- The Start/Stop button follows the machine state: `ready`, `paused` and a failed homing
  (`homing_failed`, not moving) start; `active`, `homing`, any other `fault` and `unknown` stop.
- After it sent an `On` the button stops, until a status shows what came of it or 3 seconds passed:
  the status that says the machine moves can be late or lost.
- After a stop it repeats `Off` every 200 ms until a status of this session confirms it and the
  state is no longer `active` or `homing`, and in `fault` that nothing moves. The remote shows **Stop not confirmed** after 2 seconds.
  It gives up repeating after 10 seconds, but keeps the warning until the machine is confirmed still.

## WebSocket

Protocol 2, additions only. Clients ignore message types and fields they do not know.

- `hello` gains `"device":{"id":"24587c7c42ab","name":"OSSM 42AB"}`, `"session":"9f3c21a7"` (the
  boot number as 8 hex digits) and `"features":["machine","operator",...]`.
- `auth` may have `"client":"viewer"` or `"client":"ost"`. Anything else, or nothing, is `app`.
- `auth` may have `"take"`, from firmware with the feature `take_over`. `false`: only when nobody else operates, else `busy`. `true`: the user
  wants to [take over](#taking-over); `"reason":"moving"` when the machine did not stand still in time. A client sends `false` when it
  connects by itself, and `true` only because its user pressed something. Without `take`, as an older client: control is given beside another
  operator, but only counts once the machine stands still.
- `auth` with `"remote":"30eda00b1600"` (its MAC address): this connection is a part of that M5 remote. It shares the operator with it.
- `{"type":"control","state":"taken","by":"m5"}`: someone took over. The client does not ask for control again by itself.
- `release` by the operator pauses the machine. (Not from an M5 remote, or an older client that did not say what it is.)
- `error` gains `"code"`: a name from [Results](#results). `message` is unchanged.
- New message `name`, with the feature `name`: `{"type":"name","name":"Bedroom","own":true}` to every client when the [name](#identity) changed,
  however that was. `own` is false when it is the usual one. `hello`, `GET /device` and the pairing messages have the name of that moment.
  The client in control changes it with `{"type":"name","name":"Bedroom"}`, see [`websocket-telemetry.md`](websocket-telemetry.md#messages-from-the-client).
- New message `machine`: directly after `hello`, before any other status, state or motion message;
  when it changes; and at least every second:

```json
{"type":"machine","session":"9f3c21a7","seq":41,"state":"active","moving":true,"homed":true,"fault":null,"operator":"ost","you":true,"pattern":7}
```

`seq` counts up within the connection, from 1. `pattern` is as in the ESP-NOW status. A `state`
message with the settings follows the first `machine` message directly.

Old commands need no counter here: every connection has its own keys and its own order, and after a
silence the machine takes control away before it reads what was still on its way.

A client may start the machine when the only fault is `homing_failed`: that homes again.

A client that connects to older firmware (no `machine` in `features`) derives the same from
`status` and `state`:

| State | From |
|---|---|
| `fault` | `status.fault` is set, or `status.homing` is `failed` |
| `homing` | `state.engine` or `status.homing` is `homing` |
| `active` | `state.engine` is `playing` or `manual`, or `status.motor` is `moving` or `stopping` |
| `paused` | `state.engine` is `paused` |
| `ready` | Else |

and the operator from `status.control`: `free` is `free`, `you` is itself, `other` is `app`.

### Finding The OSSM

- `GET /device` on port 80, without a key: `{"type":"device","id":"24587c7c42ab","name":"OSSM 42AB","protocol":2,"version":"2.5.0","pairing":"closed"}`.
  `pairing` is `open` while the window is. Older firmware answers 404 and has no pairing. It says who answers, not that it is true:
  only the handshake proves that.
- mDNS: `ossm.local` as before, `ossm-42ab.local` for this one, and the service `_ossm._tcp` with the usual name of the OSSM and
  `id=24587c7c42ab` in its TXT record. With two machines on one network `ossm.local` can be either of them.
- An app remembers a machine by its **ID**. Another ID at a known address is another machine, and gets nothing.

### Pairing Over The WebSocket

The numeric comparison of Bluetooth LE Secure Connections (Core Specification, Vol 3, Part H, 2.3.5.6.2) with the same
building blocks: ECDH on P-256, a commitment before the nonces, and six digits to compare. The app is the initiator, the OSSM the responder.
Someone in between has one chance in a million per attempt, and an attempt needs the user to open the window.

On a new connection to `/ws` the app sends `pair` as its first message, instead of its handshake. The OSSM's own handshake message
is on its way already; the app ignores it. The messages are text. Bytes are base64, with padding.

| From | Message |
|---|---|
| App | `{"type":"pair","app":"<16 hex digits>","name":"OST on laptop","key":"<64 bytes>"}` |
| OSSM | `{"type":"pair","state":"started","id":"24587c7c42ab","name":"OSSM 42AB","key":"<64 bytes>","commit":"<32 bytes>"}` |
| App | `{"type":"pair","nonce":"<16 bytes>"}` |
| OSSM | `{"type":"pair","state":"waiting","nonce":"<16 bytes>","seconds":60}` |
| OSSM | `{"type":"pair","state":"allowed"}` |

`app` is random, chosen once by the app for this machine. `name` is 1 to 24 printable ASCII characters without `"` and `\`.
A key is the uncompressed point without the leading 4: X and Y, 32 bytes each.

```
T      = SHA-256("ossm-pair-v1" || app key || OSSM key || device ID (6) || app (8) || length of name (1) || name)
commit = HMAC-SHA256(OSSM nonce, "ossm-pair-v1 commit" || T)
code   = first 4 bytes, big endian, of HMAC-SHA256(app nonce, "ossm-pair-v1 compare" || T || OSSM nonce), modulo 1000000
key    = HKDF-SHA256(salt = app nonce || OSSM nonce, secret = X of the shared point, info = "ossm-pair-v1 keys" || T, 32 bytes)
```

- The app checks `commit` before it shows the code, and stops when it is wrong.
- Both show the code. The code is only for comparing: nobody types it, and it opens nothing.
- Instead of the next message the OSSM can send a last `state`: `closed` (the window is not open), `busy` (another request
  waits), `full` (8 apps), `moving` (the machine must stand still), `invalid`, `refused`, or `expired`. Then the connection closes.
- After `allowed` the app connects again with its key. That proves the key, and that the OSSM is the one from the pairing. The app also
  tries this when the connection broke while it waited.
- To give up the app closes the connection.
- The app never starts an attempt by itself, and never shows or logs the key. [`device-link/pairing.json`](device-link/pairing.json)
  has a complete example.

### The Key Of An App

- Its handshake has `"client":"<app>"` next to `salt` and `proof`, and its own key everywhere the access key was. Without `client` it is the
  shared access key, as before.
- The OSSM does not know this app (any more): `{"type":"handshake","ok":false,"reason":"forgotten"}`, close code 4001. The app then asks to pair
  again; it does not fall back to the shared key by itself.
- `hello` has `"app":{"granted":false}`: whether it may take control without asking. `codeChange` is false: an app cannot change the control
  code, and `code` gives `not_in_control`.

### Asking For Control

A paired app watches. Control needs a second yes on the remote, or the control code as before.

- `{"type":"auth","client":"ost"}`, without `code`: `ok` when it was allowed already, else `{"type":"auth","ok":false,"reason":"consent"}`.
- `{"type":"auth","client":"ost","ask":true}` puts the question on the remote:
  `{"type":"auth","ok":false,"reason":"asked","seconds":60}`, and later `{"type":"auth","ok":true}` or one with `reason` `refused`, `expired`,
  `busy` (another request waits, or another client has control) or `no_remote` (no remote that can answer is in reach).
- The consent holds for this app until the machine restarts, the app releases control, it was away for 10 minutes, or it is forgotten.
- `release` while the question waits takes the question back.
- With `"take":false` or `true` next to `ask` the question also comes while someone else operates. Allowing it is the yes to
  [take over](#taking-over): the machine pauses first. When someone takes over from the app its consent ends.
- Consent moves nothing: the app starts only when its user says so.
