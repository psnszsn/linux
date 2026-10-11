.. SPDX-License-Identifier: GFDL-1.1-no-invariants-or-later
.. c:namespace:: V4L

.. _v4l2-pix-fmt-mtisp-sbggr10:
.. _v4l2-pix-fmt-mtisp-sgbrg10:
.. _v4l2-pix-fmt-mtisp-sgrbg10:
.. _v4l2-pix-fmt-mtisp-srggb10:

**************************************************************************************************************************************************
V4L2_PIX_FMT_MTISP_SBGGR10 ('MBBA'), V4L2_PIX_FMT_MTISP_SGBRG10 ('MBGA'), V4L2_PIX_FMT_MTISP_SGRBG10 ('MBgA'), V4L2_PIX_FMT_MTISP_SRGGB10 ('MBRA')
**************************************************************************************************************************************************

====================
10-bit Bayer formats
====================

Description
===========

These four pixel formats are written by the raw image DMA engines of
MediaTek camera ISPs. They are raw sRGB / Bayer formats with 10 bits per
sample, packed as a little-endian bit stream: every 4 pixels are stored in
5 bytes, with the first pixel in the least significant bits of the first
byte. Each line is padded to ``bytesperline``.

This differs from :ref:`V4L2-PIX-FMT-SRGGB10P`, which stores the 8 most
significant bits of each of the 4 pixels first and the 2 least significant
bits of all of them in the fifth byte. In other respects this format is
similar to :ref:`V4L2-PIX-FMT-SRGGB10`.

Below are the first 4 pixels of a line in V4L2_PIX_FMT_MTISP_SBGGR10
format.

**Byte Order.**
Each cell is one byte.

.. flat-table::
    :header-rows:  0
    :stub-columns: 0

    * - start + 0:
      - B\ :sub:`00`\ (bits 7--0)
    * - start + 1:
      - G\ :sub:`01`\ (bits 5--0) << 2 | B\ :sub:`00`\ (bits 9--8)
    * - start + 2:
      - B\ :sub:`02`\ (bits 3--0) << 4 | G\ :sub:`01`\ (bits 9--6)
    * - start + 3:
      - G\ :sub:`03`\ (bits 1--0) << 6 | B\ :sub:`02`\ (bits 9--4)
    * - start + 4:
      - G\ :sub:`03`\ (bits 9--2)
