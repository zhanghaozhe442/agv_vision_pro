#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""BLE串口透传：后台连接/通知，供原Link线程继续处理参数与曲线。"""
import asyncio
import re
import sys
import threading
import time

SERVICE_UUID = '0000ffe0-0000-1000-8000-00805f9b34fb'
DATA_UUID = '0000ffe1-0000-1000-8000-00805f9b34fb'
RX_LIMIT = 256 * 1024
WRITE_TIMEOUT = 8


def _bleak():
    # USB调试不依赖BLE；缺依赖只在选择BLE时提示。
    try:
        from bleak import BleakClient, BleakScanner
    except ImportError as error:
        raise IOError('缺少BLE组件，请用面板运行环境安装 bleak==3.0.2') from error
    return BleakClient, BleakScanner


def device_address(text):
    """接受扫描选项或手填MAC，不靠设备名字区分同名模块。"""
    match = re.search(r'(?i)(?:[0-9a-f]{2}:){5}[0-9a-f]{2}', text)
    if not match:
        raise ValueError('请先扫描并选择BLE模块，或输入完整蓝牙地址')
    return match.group().upper()


def scan_devices(timeout=6, prior_address=None):
    """由面板后台线程调用；不配对、不发送业务命令。"""
    _, scanner = _bleak()

    async def scan():
        found = await scanner.discover(timeout=timeout, return_adv=True)
        devices = []
        for device, advert in found.values():
            name = advert.local_name or device.name or ''
            uuids = [s.lower() for s in advert.service_uuids]
            # hc05V2.3_le广播不带服务UUID，必须保留有名字的设备。
            if name or SERVICE_UUID in uuids:
                devices.append((name or '未命名BLE', device.address.upper(), advert.rssi, device))
        if prior_address and not any(item[1] == prior_address for item in devices):
            paired = await find_windows_paired_device(prior_address)
            if paired:
                devices.append((paired.name, paired.address, None, paired))
        devices.sort(key=lambda d: (not any(s in d[0].upper() for s in ('HC-05', 'BT04', 'BT-04')),
                                    d[2] is None, -(d[2] or 0)))
        return devices

    return asyncio.run(scan())


async def _windows_paired_records(address):
    address = device_address(address)
    from winrt.windows.devices.bluetooth import BluetoothLEDevice
    from winrt.windows.devices.enumeration import DeviceInformation, DeviceInformationKind
    selector = (BluetoothLEDevice.get_device_selector_from_pairing_state(True)+
                ' AND System.Devices.Aep.DeviceAddress:="'+address.lower()+'"')
    return await asyncio.wait_for(
        DeviceInformation.find_all_async(selector, None, DeviceInformationKind.ASSOCIATION_ENDPOINT), 3)


async def find_windows_paired_device(address):
    """用已有配对识别设备，已连接的外设可能暂停广播。"""
    if sys.platform != 'win32':
        return None
    from bleak.backends.device import BLEDevice
    try:
        devices = await _windows_paired_records(address)
    except (TimeoutError, OSError):
        return None
    for info in devices:
        if info.pairing.is_paired:
            # Bleak 3.0.2 的 WinRT 后端可直接使用 BLEDevice 的地址。
            return BLEDevice(device_address(address), info.name or '已配对BLE', None)
    return None


async def _repair_windows_pairing(address):
    """手动修复重连时，只删除指定地址的 HC-05 配对记录。"""
    if sys.platform != 'win32':
        raise IOError('配对修复只支持 Windows')
    from winrt.windows.devices.enumeration import DeviceUnpairingResultStatus
    for info in await _windows_paired_records(address):
        if not info.pairing.is_paired:
            continue
        if (info.name or '').upper() != 'HC-05':
            raise IOError('所选地址的已配对设备不是 HC-05，未删除配对')
        result = await asyncio.wait_for(info.pairing.unpair_async(), 8)
        if result.status not in (DeviceUnpairingResultStatus.UNPAIRED,
                                 DeviceUnpairingResultStatus.ALREADY_UNPAIRED):
            raise IOError('无法删除所选 HC-05 的配对记录，状态 %s' % result.status)
        # 等旧连接释放，重新扫描后在本次连接内完成配对。
        await asyncio.sleep(4)
        break


class BleSerial:
    """兼容原串口read/write接口；不重连、不重放，close不等待射频超时。"""

    def __init__(self, address, cancel=None, timeout=40, device=None, repair_pairing=False):
        self.address = device_address(address)
        self._device = device
        self._repair_pairing = repair_pairing
        self._cancel = cancel or threading.Event()
        self._lock = threading.Lock()
        self._ready = threading.Event()
        self._closed = threading.Event()
        self._close_requested = threading.Event()
        self._rx = bytearray()
        self._error = None
        self._loop = None
        self._task = None
        self._client = None
        self.is_open = False
        self.connected_at = 0
        self.last_notify_at = 0
        self.received_bytes = 0
        self._thread = threading.Thread(target=self._run, daemon=True, name='AGV-BLE')
        self._thread.start()
        deadline = time.monotonic() + timeout
        # 构造函数本身只在面板打开连接的后台线程运行。
        while not self._ready.wait(.05):
            if self._cancel.is_set() or time.monotonic() >= deadline:
                self.close()
                raise IOError('BLE连接已取消' if self._cancel.is_set() else 'BLE连接超时，请检查模块供电及占用')
        if self._cancel.is_set() or not self.is_open:
            self.close()
            raise IOError(self._error or 'BLE连接已取消')

    def _fail(self, message):
        with self._lock:
            if self._error is None:
                self._error = message
            self.is_open = False
        self._closed.set()

    def _disconnected(self, client):
        if not self._closed.is_set():
            if not self._ready.is_set():
                # 初始化异常由当前步骤报告，避免覆盖 GATT 或通知订阅错误。
                self._closed.set()
                return
            now = time.monotonic()
            duration = now-self.connected_at if self.connected_at else 0
            age = now-self.last_notify_at if self.last_notify_at else duration
            message = 'BLE已断开（连接%.1fs，最后数据%.1fs前，接收%d字节）；请重连，未重发旧命令' % (
                duration, age, self.received_bytes)
            if sys.platform == 'win32' and 20 <= duration <= 40 and age < 2:
                message += '。HC-05反复约30秒掉线时，可点面板的“修复重连”'
            self._fail(message)

    def _notify(self, characteristic, data):
        with self._lock:
            overflow = len(self._rx) + len(data) > RX_LIMIT
            if not overflow and not self._closed.is_set():
                self._rx.extend(data)
                self.received_bytes += len(data)
                self.last_notify_at = time.monotonic()
        if overflow:
            self._fail('BLE接收缓存溢出，请重连；不再使用残缺数据')

    async def _session(self):
        client_type, scanner = _bleak()
        if self._repair_pairing:
            await _repair_windows_pairing(self.address)
            device = None
        else:
            device = self._device or await find_windows_paired_device(self.address)
        if device is None:
            device = await scanner.find_device_by_address(self.address, timeout=12)
        if device is None:
            raise IOError('找不到BLE模块 '+self.address+'，请确认供电且没有被其他程序连接')
        # 实测这款 HC-05 可以在未配对时接收写入，但 ACK 回传依赖配对。
        name = (device.name or '').upper()
        pair = sys.platform == 'win32' and name == 'HC-05'
        if self._repair_pairing and not pair:
            raise IOError('所选设备未广播 HC-05 名称，配对修复已停止')
        self._client = client_type(device, pair=pair, timeout=15,
                                   disconnected_callback=self._disconnected,
                                   winrt={'use_cached_services': False})
        stage = 'Windows配对或打开GATT数据服务' if pair else '打开GATT数据服务'
        try:
            await self._client.connect()
            if self._closed.is_set() or not self._client.is_connected:
                raise IOError('初始化期间设备断开')
            self.connected_at = time.monotonic()
            stage = '检查BLE数据通道'
            channel = self._client.services.get_characteristic(DATA_UUID)
            if channel is None:
                hint = '请核对设备地址'
                if pair and not self._repair_pairing:
                    hint = '请点面板的“修复重连”重建该模块配对'
                raise IOError(f'{self.address} 本次未枚举到 FFE1 透传特征；{hint}')
            if not {'write', 'notify'} <= set(channel.properties):
                raise IOError(f'{self.address} 的 FFE1 缺少写入或通知属性，请核对设备地址')
            stage = '订阅FFE1回传'
            await asyncio.wait_for(self._client.start_notify(channel, self._notify), 8)
            # 订阅后给模块通知链路留出准备时间，再开放面板心跳。
            await asyncio.sleep(1.2)
            if self._closed.is_set() or not self._client.is_connected:
                raise IOError('初始化期间设备断开')
            self.is_open = True
            self._ready.set()
            while not self._closed.is_set():
                await asyncio.sleep(.05)
        except Exception as error:
            detail = '超时，请检查模块供电或是否被其他设备占用' if isinstance(error, TimeoutError) else str(error) or type(error).__name__
            raise IOError(stage+'失败：'+detail) from error
        finally:
            self.is_open = False
            self._closed.set()
            try:
                await asyncio.wait_for(self._client.disconnect(), 3)
            except Exception:
                pass

    def _run(self):
        async def run():
            self._loop = asyncio.get_running_loop()
            self._task = asyncio.current_task()
            if not self._closed.is_set():
                await self._session()
        try:
            asyncio.run(run())
        except asyncio.CancelledError:
            pass
        except Exception as error:
            self._fail('BLE连接错误：'+str(error))
        finally:
            self.is_open = False
            self._ready.set()
            self._closed.set()

    def _check(self):
        if not self.is_open or self._closed.is_set():
            raise IOError(self._error or 'BLE连接已关闭')

    @property
    def in_waiting(self):
        self._check()
        with self._lock:
            return len(self._rx)

    def read(self, size):
        self._check()
        with self._lock:
            data = bytes(self._rx[:size])
            del self._rx[:size]
        return data

    async def _write(self, data):
        # 按默认ATT有效载荷20字节切包；原协议的换行/浮点帧由Link拼回。
        for offset in range(0, len(data), 20):
            self._check()
            await self._client.write_gatt_char(DATA_UUID, data[offset:offset+20], response=True)
        return len(data)

    def write(self, data):
        self._check()
        if not data:
            return 0
        if len(data) > 1024:
            raise IOError('BLE单条命令超过1024字节，未发送')
        operation = self._write(bytes(data))
        future = None
        try:
            future = asyncio.run_coroutine_threadsafe(operation, self._loop)
            # 等待发生在原Link工作线程，GUI只入队；失败立即封闭整条连接。
            return future.result(timeout=WRITE_TIMEOUT)
        except Exception as error:
            if future is not None: future.cancel()
            else: operation.close()
            self._fail('BLE发送失败：'+str(error)+'；请重连，未重发命令')
            self.close()
            raise IOError(self._error) from error

    def close(self):
        if self._close_requested.is_set():
            return
        self._close_requested.set()
        self._closed.set()
        self.is_open = False
        # GUI断开/取消无需等待Windows蓝牙调用返回。
        if self._loop is not None and self._task is not None:
            try:
                self._loop.call_soon_threadsafe(self._task.cancel)
            except RuntimeError:
                pass
