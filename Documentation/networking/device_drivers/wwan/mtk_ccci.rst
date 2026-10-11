.. SPDX-License-Identifier: GPL-2.0-only

=============================================
mtk_ccci driver for the MediaTek MT6878 modem
=============================================

The mtk_ccci driver runs the on-chip modem of the MediaTek MT6878 SoC. The
boot loader loads and authenticates the modem firmware; the driver powers
the modem, answers its boot handshake and serves the board data it asks
for, and exposes the modem through the WWAN framework.

The modem keeps its configuration and RF calibration (NVRAM) in files that
the host serves. It cannot boot without them, so the driver leaves the
modem off until a file system daemon opens the file system port.

Ports
=====

``/dev/wwan<N>ccci-fs<M>`` (type ``CCCI_FS``)
  The file system channel of the modem. Opening the port powers the modem
  on and boots it, closing it powers the modem off. Only one process can
  open it.

  Each read returns one request frame of the modem: a 16-byte CCCI header
  followed by the request. The fourth 32-bit word of the header is the
  request slot (0-4), bit 31 of the first word flags a fragment that more
  frames of the same request follow. Read with a 64 KiB buffer; a shorter
  read returns the start of the frame and the next read the rest.

  Each write sends one response frame, a CCCI header followed by the
  response, for the slot of a complete request. The header carries channel
  15, the frame length in its second word and the slot of the request in
  its fourth word. A write fails with ``-EAGAIN`` while the transmit ring of
  the modem is full, and with ``-EPROTO`` when no complete request of that
  slot waits for a response.

  When the modem fails (boot failure, exception, watchdog), the driver
  powers it off and hangs the port up: reads and writes fail and poll
  reports ``POLLHUP``. A new port then replaces it.

``/dev/wwan<N>at<M>`` (type ``AT``)
  The AT command port of the modem. It appears once the modem has loaded
  its files and is ready, and disappears when the modem stops. What the
  modem sends while the port is closed is dropped.

Network interfaces
==================

IP packets go through the DPMAIF engine, as raw IP without a link layer
header. Each data session of the modem (PDN) is a WWAN link whose ID is the
session ID the modem reports, 0 to 20 (8 is reserved). Like the AT port,
the links exist while the modem runs: the interface of link 0 appears when
the modem is ready, others are added with::

  ip link add dev wwan0-1 parentdev wwan0 type wwan linkid 1

and all of them are removed when the modem stops.

The modem boots with its radio off (``AT+CFUN=4``).

System sleep
============

The modem keeps running while the system sleeps, with its connections:
its power domain stays on and the driver retains all its state. The
system enters sleep only once the modem has been ready, the rings to and
from the modem are empty and no file system request waits for its
response; otherwise suspend fails with ``-EBUSY`` and is retried. Data
from the modem wakes the system. Hibernation is refused while the modem
runs.
