import struct
from unittest.mock import MagicMock, Mock

import usb1

from openpilot.system.hardware.chestnut import monitoring


def test_chestnut_late_enumeration_and_reconnect(monkeypatch):
  # The libusb device list can lag sysfs and remain stale for the life of a context.
  devices = [None, 'pending', 'denied', 1, 1, 1, None, None, 2]
  waits, opened, handles, contexts, samples = [], [], [], [], []
  gpu = monitoring.messaging.new_message('chestnutGpuState').chestnutGpuState
  gpu.gpuClockMhz = 900
  sm = MagicMock()
  sm.__getitem__.return_value = gpu
  sm.seen = {'chestnutGpuState': True}
  sm.valid = {'chestnutGpuState': True}
  sm.alive = {'chestnutGpuState': True}
  pm = Mock()

  def record(topic, msg):
    assert topic == 'chestnutState'
    state = msg.chestnutState
    samples.append((len(waits), msg.valid, state.supplyVoltage, state.pcieLtssm, state.gpuClockMhz))

  def new_context():
    device = devices[len(waits)]
    ctx = MagicMock()
    ctx.__enter__.return_value = ctx
    contexts.append(ctx)

    def open_device(vendor, product, *, skip_on_error):
      assert (vendor, product, skip_on_error) == (0x3801, 1, True)
      opened.append(device)
      if device in (None, 'pending'):
        return None
      if device == 'denied':
        raise usb1.USBErrorAccess()
      handle = Mock()

      def read(_request_type, request, _value, _index, _length, *, timeout):
        if devices[len(waits)] != device:
          raise usb1.USBErrorNoDevice()
        return struct.pack('<Hh?', 13000 + device, 500, False) if request == 0xc0 else b'\x78'

      handle.controlRead.side_effect = read
      handles.append(handle)
      return handle

    ctx.openByVendorIDAndProductID.side_effect = open_device
    return ctx

  def wait(period):
    waits.append(period)
    sm.alive['chestnutGpuState'] = len(waits) != 4

  monitor = Mock()
  monitor.wait.side_effect = wait
  monitor.is_set.side_effect = lambda: len(waits) == len(devices)
  pm.send.side_effect = record
  descriptor = {'vendorId': 0x3801, 'productId': 1, 'product': monitoring.CHESTNUT_USB_PRODUCT}
  monkeypatch.setattr(monitoring, 'get_usb_state', lambda: [descriptor] if devices[len(waits)] is not None else [])
  monkeypatch.setattr(monitoring.usb1, 'USBContext', new_context)
  monkeypatch.setattr(monitoring.messaging, 'PubMaster', lambda _: pm)
  monkeypatch.setattr(monitoring.messaging, 'SubMaster', lambda _: sm)

  monitoring.chestnut_state_thread(monitor)

  assert samples == [(3, True, 13001, 0x78, 900), (4, False, 13001, 0x78, 0), (5, True, 13001, 0x78, 900),
                     (6, False, 0, 0, 900), (8, True, 13002, 0x78, 900)]
  assert opened == ['pending', 'denied', 1, 2]
  assert waits == [1, 1, 1, 0.1, 0.1, 0.1, 1, 1, 0.1]
  for handle in handles:
    handle.close.assert_called_once_with()
  for ctx in contexts:
    ctx.__exit__.assert_called_once()
