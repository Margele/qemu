Ninebot dashboard boards (``bes2003-tft``, ``gd32-dis``)
========================================================

These two machines model the boards behind the TFT dashboard of a Ninebot
scooter well enough to run the original, unmodified firmware in real time:

- ``bes2003-tft``: the dashboard itself, a BES2003 (best2003) SoC with a
  Cortex-M33 application processor (AP) and two Cortex-A7 cores, running
  NuttX on both sides.
- ``gd32-dis``: the GD32F460-class Cortex-M4 board that sits on the vehicle
  bus next to the dashboard (bus node 0x01) and turns handlebar buttons into
  key words for it.

This project is not affiliated with Segway-Ninebot or Bestechnic.  **No
firmware, flash dump or key is included.**  The images must come from a
device you own.

The models were written against the firmware rather than against
documentation.  Registers the firmware never touches are not modelled.  An
access to unknown MMIO is logged once per address and reads as zero.  The
models have been developed and tested on macOS hosts with TCG
(``-accel tcg,thread=multi``).

The patches also implement the Event Register for AArch32 A-profile CPUs
(real ``WFE``/``SEV``/``SEVL``, so idle A7 cores halt instead of spinning).
They also opt the Cocoa UI out of App Nap so that host timers keep running
when the window is covered.

Two additions concern speed rather than devices: the ``bespace`` TCG plugin
holds every core to the instruction rate of the hardware, and two
environment variables give selected vCPUs larger softmmu TLBs.  See
`Emulation speed`_.

``bes2003-tft``
---------------

Hardware
~~~~~~~~

- AP: Cortex-M33 in its own CPU cluster, NVIC/SysTick from the armv7m
  container.
- A7: two Cortex-A7 SMP cores in a second cluster, GICv2 via
  ``a15mpcore_priv``.
- Clock/reset (CMU, AONCMU, PSC) and the analog register file behind ISPI,
  SP804-like dual timers (32 kHz and 6 MHz, AP and A7 copies) and
  SP805-style watchdogs that never fire.
- The PMU GPADC behind ISPI: a conversion completes after 1 ms with a fixed
  mid-scale reading on every enabled channel and raises AP interrupt 60.
- GPIO: unconnected inputs read high, except GPIO30 (media amplifier
  enable), which the board pulls down.
- Two 16 MiB GD25Q128 serial NOR flashes behind the BES NOR controllers,
  including the address remap used after an update.  PSRAM and UHS PSRAM
  controllers and PHYs.  PL080-like DMA (DMA0/DMA1).  The TRNG.
- Four PL011-like UARTs with RX DMA.
- TRANSQ mailboxes between AP and A7, and between AP and the Wi-Fi
  subsystem.
- Bluetooth: the intersystem transport with a minimal built-in HCI
  controller, or an external one over a chardev.
- Wi-Fi: a WSM radio behind TRANSQ.  Management and EAPOL frames go to an
  external station model.  Data frames are bridged to a QEMU netdev.
- MIPI DSI with a virtual DCS panel, and LCDC scanout to an 854x480
  graphic console.  The panel follows the DSI PHY PLL, pixel clock
  divider and frame totals.  A 1.048 frame-time multiplier matches
  measurements on the vehicle (about 40.8 Hz with the stock settings).
  At 97% lane utilization or higher, scanout continues but the model
  blanks the panel.
- The LCDC video layer reads planar I420 with separate pitches, scales
  it to the programmed window and blends it with the graphics layer.
  It models U/V and red/blue swaps, constant alpha and RGB color keying.
  Color key behavior has not been verified on the physical panel.

Memory map and boot
~~~~~~~~~~~~~~~~~~~

``flash0`` is mapped at 0x0C000000 (aliases 0x28000000 and 0x2C000000).
``flash1`` is mapped at 0x0E000000 (aliases 0x2A000000 and 0x2E000000).

The on-chip ROM is not available and is not executed.  Its hand-off is
modelled instead, so a full OTA update can install and boot:

- On every reset the boot vector is SP 0x201FFF00.  PC is 0x0C0C0011 for the
  application, or 0x0C040011 for the OTA image when bit 23 of the AON
  bootmode register (0x38) is set.
- If the update commit marker ``ZZZZ`` is present at flash offset 0xFC0000,
  and an AP image header is present at 0x880000, the NOR controller remaps
  logical 0x40000..0x7FFFFF to physical 0x800000 (the installed bank).

RAM and NOR contents survive a guest reset.

Machine options
~~~~~~~~~~~~~~~

``flash0=<file>``, ``flash1=<file>``
  Raw 16 MiB images of the main and the second ("hidden") NOR flash, laid
  out exactly as on the device.

``persist=on|off``
  Write the NOR contents back to the image files on every guest reset and
  when QEMU exits.  Default ``off``.

``pacer=on|off``
  Default ``on``.  Run a host thread that wakes the main loop at each
  ``QEMU_CLOCK_VIRTUAL`` deadline.  Without ``ppoll()`` (macOS), QEMU rounds timer deadlines up to
  a whole millisecond, which delays the guest scheduler tick, panel timing
  and UART byte pacing.  Guest-visible behaviour is unchanged.

``bt-chardev=<id>``
  External Bluetooth controller, see below.

``wifi-chardev=<id>``, ``wifi-netdev=<id>``
  External Wi-Fi station and IP data plane, see below.

``ctl-chardev=<id>``
  Control and event channel, see below.

Serial ports
~~~~~~~~~~~~

===========  ==========  ==================================================
``-serial``  UART base   Use
===========  ==========  ==================================================
serial0      0x4000B000  firmware console (boot log)
serial1      0x4000C000  unused by the firmware we tested
serial2      0x4000D000  vehicle bus to the VCU (raw bytes, see below)
serial3      0x40016000  unused by the firmware we tested
===========  ==========  ==================================================

Vehicle bus frames look like ``5A A5 len src dst cmd index data.. ck16``,
where ``ck16 = ~sum(len..data)`` in little endian.  The dashboard is node
0x23 and the VCU is node 0x01.  The AP firmware only starts the A7 cores and
the UI after a VCU has answered on this port.  Something must therefore
play the VCU on serial2: the ``gd32-dis`` machine plus a bridge, or a
script.  Every received byte is delivered at the baud rate the guest
programmed, measured in virtual time.

Bluetooth (``bt-chardev``)
~~~~~~~~~~~~~~~~~~~~~~~~~~

Both directions use the same framing: ``A5, channel, length (LE16)``
followed by an H4 HCI packet (the packet type byte comes first).  The
firmware's commands and ACL data go out on this chardev, and anything that
arrives is delivered to the firmware as controller output.  The peer
therefore implements the controller, plus any remote devices such as a
phone or tire pressure sensors.

Without ``bt-chardev``, a minimal built-in controller answers the
initialisation commands, and ACL traffic is dropped.

Wi-Fi (``wifi-chardev`` / ``wifi-netdev``)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The firmware runs an access point.  Management and EAPOL frames it
transmits go to the external station model on ``wifi-chardev``.  The
model's answers are delivered to the firmware as WSM receive indications.
Both directions use ``A6, type, length (LE16), payload``:

- QEMU to model:

  - type 1: ``if_id, queue/link, wsm flags, 0`` followed by the 802.11
    frame.
  - type 2: ``'C'``, the WSM id (LE16) and the command payload for every
    WSM command except TX.  A bare ``'R'`` is sent on a radio reset.

- Model to QEMU:

  - type 1: ``if_id, link_id, encryption (0 or 3), rssi (int8)`` followed by
    the 802.11 frame.
  - type 3: link state.  The fields are ``flags`` (bit 0 = station known,
    bit 1 = link up), ``if_id``, ``link_id``, ``protection`` (bit 0 = strip
    an 8-byte IV, bit 1 = strip an 8-byte ICV), then the station
    MAC (6 bytes) and the BSSID (6 bytes).

Once the link is up, data frames are converted to and from Ethernet and
exchanged with ``wifi-netdev``.  A ``-netdev user`` there acts as the
phone's IP stack.  In the example below it uses 192.168.1.2, and the
firmware is 192.168.1.1.  ``hostfwd`` can expose firmware services to the
host.  Frames coming from the netdev are numbered with CCMP packet numbers
from 0x100000 up, above the station model's own, so the firmware's replay
check accepts them.

Control channel (``ctl-chardev``)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Newline-terminated text.  The machine emits:

- ``key <qcode> down|up``: a key event from the QEMU window.  The firmware
  receives its buttons from the vehicle bus, so the peer decides what a key
  means.
- ``uart <index> <ibrd> <fbrd>``: the guest programmed a UART baud rate.
- ``reset <n> ap|ota <bootmode> original|candidate``: a system reset, and
  the image chosen by the boot model.

It accepts debug commands:

- ``poke <hex addr> <hex u32>``, answered with ``poked ...``.
- ``peek <hex addr> [words]`` (up to 16 words), answered with
  ``peek <addr> <words..>``.

Every 5 seconds a status line (PCs, mailbox, Bluetooth, Wi-Fi and IP
counters) is printed on stderr.

Audio fixture
~~~~~~~~~~~~~

The internal codec is not modelled.  For audio tests, the environment
variables ``BES2003_QA_MIC_INPUT`` and ``BES2003_QA_SPEAKER_OUTPUT`` (two
different files, both set) enable a plain register file at the codec's
address (0x40380000) and serve the DMA0 channels that read or write its
FIFO at 16 kHz.  The microphone file (raw S16 mono) is played to the
firmware in a loop, and the samples the AP plays are written to the
speaker file.  QEMU exits at start-up if a file cannot be opened.

Example
~~~~~~~

.. code-block:: bash

  $ qemu-system-arm -accel tcg,thread=multi \
      -M bes2003-tft,flash0=flash0.bin,flash1=flash1.bin,pacer=on,bt-chardev=bt,ctl-chardev=ctl,wifi-chardev=wifi,wifi-netdev=wlan \
      -chardev socket,id=bt,host=127.0.0.1,port=4603,server=on,wait=on \
      -chardev socket,id=ctl,host=127.0.0.1,port=4604,server=on,wait=on \
      -chardev socket,id=wifi,host=127.0.0.1,port=4605,server=on,wait=on \
      -netdev user,id=wlan,net=192.168.1.0/24,host=192.168.1.2,restrict=off \
      -serial file:console.log -serial null \
      -serial tcp:127.0.0.1:4602,server=on,wait=on -serial null

``gd32-dis``
------------

A GD32F460-class Cortex-M4 running the original application image (build id
``VCU_..._GD32F460``).  NVIC, SysTick, the FPU and exception handling come
from the armv7m container.  The other modelled peripherals are RCU, PMU/DAC
handshakes, EXTI, the free watchdog, the RTC calendar and wake-up timer,
GPIO (unconnected inputs read high), the USART/UART bank, ADC, general timers with timer-driven DMA, DMA0/DMA1, both CAN controllers
(bxCAN-style mailboxes, filters and RX FIFOs), a GD25Q128 serial NOR, and an
LSM6DSL-compatible IMU (stationary unless overridden on the control
channel).  Main flash is also mapped at address 0, as with BOOT0 = 0.  The
firmware programs SysTick for a 240 MHz core clock.  The machine runs at
wall-clock rate.

With the vehicle switched off the firmware goes to sleep after about 12 s:
it stops SysTick and waits in WFI.  The RTC wake-up timer (EXTI line 22)
wakes it once a second to feed the watchdog.  A falling edge on PD2, or on
the receive pin of USART2 or USART5, ends the sleep; the bytes that arrive
while such a pin is an EXTI input are lost, as on the board.

Boot
~~~~

There is no bootloader dump.  The application is placed at 0x08010400 and
started from its own vector table.  The application verifies its 1 KiB
package header at 0x08010000, and without it the firmware faults.  Either
pass the decrypted package (header plus application) with ``-kernel``, or
pass the application with ``-kernel`` and the header with ``header=``.

Machine options
~~~~~~~~~~~~~~~

``header=<file>``
  Package header, or a whole package to take the header from.

``nvdata=<file>``
  Raw image preloaded into the external serial NOR from offset 0 (at most
  16 MiB; the rest stays erased).  The firmware keeps its serial number
  and stored registers there.

``pd2=on|off``
  Level of the PD2 input (the active-low button).  It can also be changed at
  run time with ``qom-set``.

``idle-fold=on|off``
  Default ``on``.  While the firmware's idle task has nothing to do, halt
  the CPU until the next interrupt instead of spinning.  The firmware image
  and RAM are untouched.

``pacer=on|off``
  Default ``on``.  As for ``bes2003-tft``.

``status=on|off``
  Default ``on``.  Print a status line every 5 seconds on stderr.

Serial ports
~~~~~~~~~~~~

Every ``-serial`` is optional.  A connected peer must keep reading.

===========  ======  ==========  ===============================================
``-serial``  UART    Address     Use
===========  ======  ==========  ===============================================
serial0      UART4   0x40005000  handlebar bus (19200 baud); the firmware polls
                                 nodes 0x13/0x14 with the vehicle-bus framing
serial1      USART5  0x40011400  link to the dashboard (115200 baud); key words
                                 leave as ``5A A5 02 01 23 03 61 lo hi ck16``
serial2      CAN0/1              13-byte CAN records, see below
serial3      --                  control channel, see below
serial4      USART2  0x40004800  raw bytes (115200 baud, node 0x09/0x08 traffic)
serial5      UART3   0x40004C00  raw bytes (9600 baud)
serial6      USART0  0x40011000  raw bytes (9600 baud, half duplex)
===========  ======  ==========  ===============================================

A CAN record has the same layout in both directions: ``u32le id`` (bit 31 =
extended id, bit 30 = remote frame, bits 28..0 = id), then ``u8 dlc``
(bits 3..0 = length, bit 7 = controller), then ``u8 data[8]`` (zero
padded).

The control channel uses text lines.  It accepts these commands:

- ``gpio <A..K> <pin> <0|1>``
- ``pd2 <0|1>``
- ``can <index> <hex id> <hex data> [x]``
- ``adc <channel> <raw>``: set an analog input (channel 0..18, 12-bit
  counts)
- ``imu <ax> <ay> <az> [<gx> <gy> <gz>]``: override the IMU's raw
  accelerometer and gyroscope counts; ``imu 0 0 0`` restores the
  stationary reading
- ``stat``
- ``ping`` (answered with ``pong``)

It emits these events:

- ``key 0xNNNN``: the firmware sent a key word to the dashboard.
- ``reset``

Example
~~~~~~~

.. code-block:: bash

  $ qemu-system-arm -M gd32-dis,header=dis_package.bin -kernel dis_app.bin \
      -display none -monitor none \
      -serial tcp:127.0.0.1:7001,server=on,wait=off,nodelay=on \
      -serial tcp:127.0.0.1:7002,server=on,wait=off,nodelay=on \
      -serial tcp:127.0.0.1:7003,server=on,wait=off,nodelay=on \
      -serial tcp:127.0.0.1:7004,server=on,wait=off,nodelay=on

To connect the two machines, a small bridge relays the vehicle bus between
``gd32-dis`` serial1 and ``bes2003-tft`` serial2, and answers the VCU
registers the dashboard reads.

Emulation speed
---------------

Virtual time follows host time in both machines, so firmware timers run in
real time.  How much code a core gets through in that time is a different
matter: TCG runs a tight loop many times faster than the chip, and heavy
code slower.

``bespace`` plugin
~~~~~~~~~~~~~~~~~~

``contrib/plugins/bespace.c`` is built when QEMU is configured with
``--enable-plugins``.  It counts the guest instructions of every vCPU,
holds each core to a given rate (a token bucket checked every 1024
instructions; a core that ran ahead waits in its own thread) and writes a
JSON report every 500 ms with the load and the achieved speed of each
core.  Arguments:

``cpuN=<name>:<instructions per second>``
  Hardware rate of vCPU index N.  In ``bes2003-tft``, index 0 and 1 are the
  Cortex-A7 cores and index 2 is the AP.

``cap=on|off``
  Hold the cores to their rates.  Default ``on``; ``off`` only measures.

``idle=<start>-<end>[:<start>-<end>...]``
  Guest code that only runs when the core is idle (firmware that polls
  instead of executing ``WFI``).  Time spent there counts as idle.

``out=<path>``
  The JSON report, rewritten every 500 ms.

``profile=on|off``
  Also write ``<out>.prof``, an instruction-weighted PC profile
  (``core pc count`` lines, cumulative since start).

``smp=<i>+<j>[+...]``
  vCPU indexes that run one SMP guest, see below.

``sevwindow=<instructions>``
  Length of the window described below.  Default 64; 0 turns it off.

.. code-block:: bash

  $ qemu-system-arm -accel tcg,thread=multi -M bes2003-tft,... \
      -plugin contrib/plugins/libbespace.dylib,cpu0=a7-0:<rate>,cpu1=a7-1:<rate>,cpu2=ap:<rate>,smp=0+1,out=speed.json

SMP guests
~~~~~~~~~~

Two hardware cores advance together.  Two vCPU threads do not: one can
stand still for a while (parked by the cap, waiting for the BQL, or not
scheduled by the host) while the other runs on.  NuttX's cross-CPU pause
handshake (``up_cpu_pause`` / ``up_cpu_paused`` / ``up_cpu_resume``) is not
safe against that.  The paused core releases ``g_cpu_paused`` and a dozen
instructions later takes ``g_cpu_resumed``.  If it is held up between the
two, the requesting core finishes its resume without waiting, and the next
pause request for the same core deadlocks both cores with interrupts
masked.  The dashboard firmware runs this handshake for every cross-core
wake-up.  Without the two measures below it froze in the emulator under
heavy monitor load.

- ``SEV`` never waits for the BQL (the wake-up of a core that is halted in
  ``WFE`` is handed to the main loop), and ``WFE`` looks for an event for
  30 microseconds before it halts the vCPU.  A vCPU that is kicked during
  that time (queued work, another core's TLB flush) stops looking and
  halts; it does not complete the ``WFE``.  The firmware starts its second
  A7 core from a single ``WFE`` without a loop, and a core let through
  early turns the MMU on before its stack is mapped: the A7 side then
  prints nothing and the AP resets the system after about 20 seconds.
- With ``smp=``, every core has a window of 64 instructions from the start
  of each translation block that contains a ``SEV`` (every NuttX
  ``spin_unlock`` is one).  Inside its window a core is not parked by the
  cap, and the other cores of the group wait in front of their own ``SEV``
  block until the window has closed, for 20 ms at most.  In other words,
  while one core is within 64 instructions of releasing a lock, the other
  does not release one.

The report counts per core ``sevGraced`` (cap waits put off), ``sevWaits``
and ``sevWaitMs`` (waits in front of a ``SEV`` block) and ``sevGaveUp``
(waits that ran into the 20 ms limit).

TLB size
~~~~~~~~

QEMU's dynamic softmmu TLB grows only on a full flush, and every flush
sizes it to what the last 100 ms used.  A guest that rarely flushes (NuttX
on the A7 cores) stays at 256 entries, too few for a framebuffer that is
walked column by column.  ``QEMU_TCG_TLB_BITS=<n>`` makes 2^n entries per
MMU index the initial and the minimum size, and
``QEMU_TCG_TLB_CPUS=<i>,<j>`` limits that to the listed vCPU indexes
(default: all).  Values outside QEMU's own range for the dynamic TLB are
ignored.
