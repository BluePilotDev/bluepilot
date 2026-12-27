# Database Tuning

Database Tuning steers your Ford with tuning chosen for the software in its steering module, in place of the
BluePilot lateral tuning you adjust by hand.

**It is on by default.** When your steering module is in BluePilot's database, the car steers with the database's
tuning from the first start. When it is not, nothing changes: BluePilot's own lateral steers with your tuning. You can
turn it off at any time with the car off. It has been driven on a 2021-23 F-150 only: see
[What has been driven](#what-has-been-driven).

- [What it is](#what-it-is)
- [Coming from BluePilot 7.1](#coming-from-bluepilot-71)
- [Turning it off or on](#turning-it-off-or-on)
- [The Database Tuning heading](#the-database-tuning-heading): which database the car runs, and its three controls
- [Update Database](#update-database): a newer database without a BluePilot update
- [Reading Steering Support](#reading-steering-support)
- [Supported vehicles](#supported-vehicles)
- [What has been driven](#what-has-been-driven)
- [Your first drives](#your-first-drives)
- [If the steering feels wrong](#if-the-steering-feels-wrong)
- [Messages from the steering module](#messages-from-the-steering-module)
- [Report Firmware Status](#report-firmware-status-how-a-steering-module-gets-added): how a steering module gets added
- [Reporting a problem](#reporting-a-problem)

## What it is

Every Ford's power steering module runs its own software, named by three part numbers. Two trucks of the same model
year can run different software and steer differently for the same command.

BluePilot keeps a database of steering module software. At each start it reads the three part numbers from your
steering module and looks them up:

- **In the database:** BluePilot steers with the tuning the database holds for that software. The BluePilot lateral
  tuning settings are grayed out, because they are not used.
- **Not in the database, or the module didn't answer:** BluePilot's own lateral steers with your tuning, as with
  Database Tuning off.

One exception: the 2024 Transit and E-Transit steering module has no lane centering. With Database Tuning on, openpilot
does not steer that vehicle at all.

The part numbers are read at every start whether Database Tuning is on or off, so
[Steering Support](#reading-steering-support) always shows what your car has.

## Coming from BluePilot 7.1

BluePilot 7.1 had no Database Tuning: the car always steered with BluePilot's own lateral and your tuning. After the
update to 8.0, Database Tuning is on:

- **If your steering module is in the database,** the car steers with the database's tuning, not yours, and the
  BluePilot lateral tuning settings are grayed out. Your tuning is kept, unchanged, for when you turn Database Tuning
  off. Steering Support shows **Full** or **Curvature**.
- **If it is not in the database, or the module didn't answer,** the car steers as it did on 7.1, with your tuning.
  Steering Support shows **Fallback** and says why.

Expect the steering to feel different on the first drive if your module is in the database. Read
[Your first drives](#your-first-drives).

**A device that already ran a `bp-dev` build before this change** has the setting stored as off, because it was off
by default then. It stays off until you turn it on.

## Turning it off or on

| Where | Path |
|---|---|
| comma 3X | Settings → BluePilot → Lateral Tuning → Database Tuning → **Database Tuning** |
| comma four | Settings → bluepilot → lat. tuning → **Database Tuning**, under the **database tuning** heading |
| sunnylink | Vehicle page → **[Lateral Tuning] Database Tuning** |

**Offroad only: change it with the car off. It applies at the next start.** With the car on, the setting is locked.
The same is true of **Disable BP Lateral Control** and **Use Pinion Yaw Sensor**: all three are read once, when the
car starts.

With Database Tuning off, BluePilot's own lateral steers every car with your tuning, as on 7.1. Your BluePilot lateral
tuning is kept while Database Tuning is on.

## The Database Tuning heading

In the lateral settings on both devices, one **Database Tuning** heading holds three controls:

1. **Database Tuning**: the setting above, on by default.
2. **Update Database**: downloads the newest database for your BluePilot version ([Update Database](#update-database)).
3. **Report Firmware Status**: sends your steering module's part numbers to the BluePilot developers
   ([Report Firmware Status](#report-firmware-status-how-a-steering-module-gets-added)). It is the same button as the
   one in the Vehicle settings, which stays there too.

On the comma 3X the heading is a section inside Lateral Tuning: tap it to open it. On the comma four it is the
**database tuning** row on the lat. tuning page, with the three controls right after it; tap it for the full text.

The heading shows which database the car ran at its last start:

| Value | What it means |
|---|---|
| **Built in** | The database that came with this BluePilot version. |
| **Downloaded** with a date and a short commit | The database Update Database downloaded. |
| **Not in the database yet: report, then update** | Your steering module's software is not in the database. Send Report Firmware Status, then use Update Database once it has been added. |
| **Not read yet** | The car hasn't been started since this software was installed. |

## Update Database

A steering module added to the database reaches your car without a BluePilot update: press **Update Database**.
Nothing downloads by itself, and a car that already works never needs it.

- **Only while the car is off.** With the car on, the button is locked. The new database applies at the next start,
  never during a drive.
- It downloads the database published for your BluePilot version over HTTPS and checks it against its published
  checksum. BluePilot then checks it again before keeping it.
- The file is kept outside the BluePilot install folder, so a BluePilot update does not remove it. At each start the
  car uses whichever is newer, the database that came with BluePilot or the downloaded one. A downloaded file the car
  can't use (after a BluePilot update, for example) is removed at that start, and the next start uses the database
  that came with BluePilot.
- On the comma 3X press **UPDATE**. On the comma four press it, then slide to update.

| Result | What it means |
|---|---|
| **Updated** with a date | The new database applies at the next start. |
| **Already up to date** | Nothing newer has been published for your BluePilot version. |
| **Not updated** with a reason | No internet, a download that didn't match its checksum, or a file BluePilot refused. The car keeps the database it had. Try again later. |

## Reading Steering Support

**Steering Support** sits directly above the Database Tuning heading. It shows what BluePilot found at the last
start. Tap it for the full text, which ends with your steering module's part numbers and how the car was recognized.

| Value | What it means |
|---|---|
| **Not read yet** | The car hasn't been started since this software was installed. |
| **BluePilot lateral** | Database Tuning is off: BluePilot's own lateral steers, with your tuning. If the text also says "BluePilot's database has this steering module", Database Tuning can steer this car when you turn it back on. |
| **Full** or **Curvature** | Database Tuning is on and steers this car. The text says whether it steers by curvature and path angle, or by curvature alone. |
| **Fallback** | Database Tuning is on but can't steer this car, so BluePilot's own lateral does, with your tuning. The text says why. |
| **Off** | BluePilot lateral control is disabled: openpilot's stock Ford command steers. |
| **Not steered (dashcam only)** or **Not steered** | openpilot doesn't steer this car at all: it runs the car as a dashcam, or it isn't enabled on this device. |
| **Lane centering denied by the steering module** | On the last drive the steering module refused lane centering. |
| **..., degraded** | Something went wrong on the last drive. The text says what. |

The reasons you may see under **Fallback**:

- **"This steering software isn't in BluePilot's database yet."** Send a
  [firmware status report](#report-firmware-status-how-a-steering-module-gets-added).
- **"This steering software is in BluePilot's database, with another data file or calibration."** Your module's
  program is known but its data is not. Send a report for this too.
- **"This steering software is known, and not yet supported."** The database lists it, without tuning to steer by yet.
- **"This steering software is older than Ford's current level."** A Ford dealer can update the power steering module.
- **A Ford service message about wheel oscillation** on some 2024 F-150s. The text asks you to have a Ford dealer update
  the power steering module.
- **"The steering module didn't answer."** The module is read again at the next start.

If the module misses the read but answered on an earlier start of this car, BluePilot steers by those part numbers,
and Steering Support says so.

## Supported vehicles

The database has steering software from these vehicles:

- F-150 2021-23, F-150 Lightning, F-150 2024-26
- Explorer 2020-24, 2025 and 2026
- Lincoln Aviator 2020-24
- Lincoln Corsair 2020-22 and 2023-24
- Escape 2020-22, 2023-24 and 2025
- Bronco Sport 2021-22 and 2025
- Maverick 2022-24
- Ranger 2024-25
- Mustang 2024 and 2025
- Mustang Mach-E 2021-22, 2023-24 and 2025

**This list is a guide, not a promise.** A vehicle on the list can carry software that is not in the database, and
some software in the database is listed only so Steering Support can name it. **Steering Support on your own car is
the answer.**

## What has been driven

Database Tuning has been driven on one vehicle: a 2021-23 F-150, for a few hundred miles of city and highway driving.

Every other vehicle on the list is undriven. The tuning for each comes from that vehicle's own steering software, but
nobody has driven it with Database Tuning on. If you drive one of those vehicles with Database Tuning on, you may be
the first. Drive it with care, and [report](#reporting-a-problem) what you find, good or bad.

## Your first drives

- Start on a road you know, with little traffic, hands on the wheel.
- Expect the steering to feel different from BluePilot's own lateral.
- Changing the BluePilot lateral tuning does nothing while Database Tuning steers. On the comma four, a tap on the
  lateral-mode badge on the driving view is ignored for the same reason.
- If anything feels wrong, take over and read [If the steering feels wrong](#if-the-steering-feels-wrong).

## If the steering feels wrong

1. Take over. Steer yourself until you can park.
2. Park and turn the car off.
3. Turn **Database Tuning** off ([where](#turning-it-off-or-on)). It is locked while the car is on.
4. Start the car. From this start BluePilot's own lateral steers with your tuning, and Steering Support shows
   **BluePilot lateral**.
5. [Report it](#reporting-a-problem), with the route of the drive where the steering felt wrong.

## Messages from the steering module

**"Turn Exceeds Steering Limit"** ("turn exceeds limit" on the comma four). With Database Tuning on, this alert also
comes up when the steering module itself says it has reached its limit. Expect it in tight, slow turns such as
roundabouts. Steer through the turn yourself; openpilot stays engaged.

**Curve speed under Smart Cruise Control.** With Database Tuning on, Smart Cruise Control plans its curve speed within
the limit the database holds for your steering module. When the module is not in the database, it plans for the lowest
limit of any module in the database, so curve speeds can differ from what you are used to.

**"Lane centering denied by the steering module."** The steering module refused lane centering on the last drive.
Either lane centering is not configured on this vehicle, or the module held a fault for that drive.

## Report Firmware Status: how a steering module gets added

A steering module can only be added to the database after someone with that software reports it. **Report Firmware
Status** is how you do that. Please send a report from every Ford, including ones already in the database: it confirms
what is on the road.

1. **Start the car.** The report uses the answers the modules gave at this start. Ignition on is enough.
2. **Make sure the device is online** (Wi-Fi or its own connection).
3. **Open Report Firmware Status.** It is in two places, and both send the same report:
   - comma 3X: Settings → BluePilot → Vehicle → **Report Firmware Status**, the last item, or Settings → BluePilot →
     Lateral Tuning → Database Tuning → **Report Firmware Status**. Press **REPORT**, then **Send**.
   - comma four: Settings → bluepilot → vehicle → **Report Firmware Status**, the last item, or Settings → bluepilot →
     lat. tuning → **Report Firmware Status**, under the **database tuning** heading. Press it, then slide to send.
     Hold the button to see what is sent.
4. **Read the result.**

   | Message | What to do |
   |---|---|
   | **Sent. Thank you!** | Done. |
   | **Not sent: no internet ...** | Connect the device and press Report again. |
   | **Not sent: the server answered ...** | Press Report again later. |
   | **Not sent: ...** with any other reason | Press Report again later. |
   | **Turn the car on once since this device started (ignition on), then report again.** | Start the car, then report. |

   On the comma four a sent report shows **sent**, "thank you!"; a failed one shows **not sent** with the message above.

**What the report holds:** this car's steering module part numbers, the other modules' software numbers, the
fingerprint, the first 12 characters of the VIN (not the serial number) and this device's dongle ID. It goes to the
BluePilot developers. Nothing is sent to the car.

**What happens next:** a report is not a promise that your software will be added. Once it has been added, press
[Update Database](#update-database) with the car off; it also arrives with a later BluePilot release. After the next
start, Steering Support shows it: the value changes from **Fallback** to **Full** or **Curvature** with Database Tuning
on.

## Reporting a problem

Post in the [BluePilot Discord](https://discord.gg/z8KAQ4qrkW) or open a
[GitHub issue](https://github.com/BluePilotDev/bluepilot/issues) with:

- what Steering Support says: the value and the full text, part numbers included;
- the route name, and roughly when in the drive it happened;
- the speed and the kind of road (tight town curve, highway, engaging in a curve).

A route is the device's recording of one drive. Upload all of its files, the full logs and not only the small default
ones, before you report. If **Connect Backend** is set to **Offline Mode**, uploads never succeed.
