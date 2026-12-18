#!/bin/sh
udevadm control --reload-rules 2>/dev/null || true
udevadm trigger --subsystem-match=intel-ipu7-psys 2>/dev/null || true
udevadm trigger --subsystem-match=dma_heap 2>/dev/null || true
