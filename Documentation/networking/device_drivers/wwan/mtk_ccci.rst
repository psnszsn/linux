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

The modem boots with its radio off (``AT+CFUN=4``).
