# -*- coding: utf-8 -*-
"""
serial_port.py —— 一个**零依赖**的串口打开器（Windows 用 ctypes 直接调 Win32）

为什么要自己写：
    课程里最常见的卡点是 `pip install pyserial` 装不上（没网、装到了别的 Python 里、
    或者是公司/学校电脑不让装包）。这个文件在 Windows 上用系统自带的 kernel32.dll
    直接开串口，**不装任何包也能用**；装了 pyserial 就优先用它（行为更标准）。

用法：
    from serial_port import open_port
    ser = open_port("COM5", 115200)
    ser.write(b"\\xAA\\x56")
    data = ser.read(64)        # 有多少读多少，不阻塞
    ser.close()

接口和 pyserial 的 Serial 尽量一致：write / read / in_waiting / close / is_open。
"""

import sys

__all__ = ["open_port", "list_ports", "PortError"]


class PortError(Exception):
    """串口打不开、写失败之类的错误。"""


# ----------------------------------------------------------------------
# 首选：pyserial（如果装了）
# ----------------------------------------------------------------------
def _open_pyserial(port, baud):
    import serial  # noqa: F401  (ImportError 由调用方处理)
    return serial.Serial(port, baud, timeout=0)


# ----------------------------------------------------------------------
# 备用：Windows 上直接用 ctypes 调 kernel32
# ----------------------------------------------------------------------
if sys.platform == "win32":
    import ctypes
    from ctypes import wintypes

    _kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)

    _GENERIC_READ = 0x80000000
    _GENERIC_WRITE = 0x40000000
    _OPEN_EXISTING = 3
    _INVALID_HANDLE = ctypes.c_void_p(-1).value
    _PURGE_RX = 0x0008
    _PURGE_TX = 0x0004

    class _DCB(ctypes.Structure):
        _fields_ = [
            ("DCBlength", wintypes.DWORD),
            ("BaudRate", wintypes.DWORD),
            ("Flags", wintypes.DWORD),      # 位域整体当一个 DWORD 用
            ("wReserved", wintypes.WORD),
            ("XonLim", wintypes.WORD),
            ("XoffLim", wintypes.WORD),
            ("ByteSize", wintypes.BYTE),
            ("Parity", wintypes.BYTE),
            ("StopBits", wintypes.BYTE),
            ("XonChar", ctypes.c_char),
            ("XoffChar", ctypes.c_char),
            ("ErrorChar", ctypes.c_char),
            ("EofChar", ctypes.c_char),
            ("EvtChar", ctypes.c_char),
            ("wReserved1", wintypes.WORD),
        ]

    class _COMMTIMEOUTS(ctypes.Structure):
        _fields_ = [
            ("ReadIntervalTimeout", wintypes.DWORD),
            ("ReadTotalTimeoutMultiplier", wintypes.DWORD),
            ("ReadTotalTimeoutConstant", wintypes.DWORD),
            ("WriteTotalTimeoutMultiplier", wintypes.DWORD),
            ("WriteTotalTimeoutConstant", wintypes.DWORD),
        ]

    class _COMSTAT(ctypes.Structure):
        _fields_ = [
            ("Flags", wintypes.DWORD),
            ("cbInQue", wintypes.DWORD),
            ("cbOutQue", wintypes.DWORD),
        ]

    _kernel32.CreateFileW.argtypes = [
        wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD, ctypes.c_void_p,
        wintypes.DWORD, wintypes.DWORD, wintypes.HANDLE]
    _kernel32.CreateFileW.restype = wintypes.HANDLE

    _kernel32.SetCommState.argtypes = [wintypes.HANDLE, ctypes.POINTER(_DCB)]
    _kernel32.SetCommState.restype = wintypes.BOOL
    _kernel32.GetCommState.argtypes = [wintypes.HANDLE, ctypes.POINTER(_DCB)]
    _kernel32.GetCommState.restype = wintypes.BOOL
    _kernel32.SetCommTimeouts.argtypes = [wintypes.HANDLE, ctypes.POINTER(_COMMTIMEOUTS)]
    _kernel32.SetCommTimeouts.restype = wintypes.BOOL
    _kernel32.SetupComm.argtypes = [wintypes.HANDLE, wintypes.DWORD, wintypes.DWORD]
    _kernel32.SetupComm.restype = wintypes.BOOL
    _kernel32.PurgeComm.argtypes = [wintypes.HANDLE, wintypes.DWORD]
    _kernel32.PurgeComm.restype = wintypes.BOOL
    _kernel32.WriteFile.argtypes = [
        wintypes.HANDLE, ctypes.c_void_p, wintypes.DWORD,
        ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p]
    _kernel32.WriteFile.restype = wintypes.BOOL
    _kernel32.ReadFile.argtypes = [
        wintypes.HANDLE, ctypes.c_void_p, wintypes.DWORD,
        ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p]
    _kernel32.ReadFile.restype = wintypes.BOOL
    _kernel32.ClearCommError.argtypes = [
        wintypes.HANDLE, ctypes.POINTER(wintypes.DWORD), ctypes.POINTER(_COMSTAT)]
    _kernel32.ClearCommError.restype = wintypes.BOOL
    _kernel32.CloseHandle.argtypes = [wintypes.HANDLE]
    _kernel32.CloseHandle.restype = wintypes.BOOL

    class Win32Serial(object):
        """够用就好的 Win32 串口：8N1、无流控、读不阻塞。"""

        def __init__(self, port, baud):
            if not str(port).upper().startswith("\\\\.\\"):
                path = "\\\\.\\" + str(port)
            else:
                path = str(port)

            self._h = _kernel32.CreateFileW(
                path, _GENERIC_READ | _GENERIC_WRITE, 0, None,
                _OPEN_EXISTING, 0, None)
            if not self._h or self._h == _INVALID_HANDLE:
                err = ctypes.get_last_error()
                raise PortError(
                    "打不开 %s（Win32 错误码 %d）。常见原因：端口号写错、"
                    "被别的软件占着（XCOM/串口助手）、线没插好。" % (port, err))

            dcb = _DCB()
            dcb.DCBlength = ctypes.sizeof(_DCB)
            if not _kernel32.GetCommState(self._h, ctypes.byref(dcb)):
                self.close()
                raise PortError("GetCommState 失败（%s）" % port)
            dcb.BaudRate = int(baud)
            dcb.ByteSize = 8
            dcb.Parity = 0          # NOPARITY
            dcb.StopBits = 0        # ONESTOPBIT
            # fBinary=1, fDtrControl=1, fRtsControl=1（和 pyserial 默认一致）
            dcb.Flags = 0x0001 | (1 << 4) | (1 << 12)
            dcb.XonLim = 2048
            dcb.XoffLim = 512
            if not _kernel32.SetCommState(self._h, ctypes.byref(dcb)):
                self.close()
                raise PortError("波特率 %s 设置失败（%s）" % (baud, port))

            to = _COMMTIMEOUTS()
            # 这三个凑在一起 = read() 立刻返回已有的字节，不等
            to.ReadIntervalTimeout = 0xFFFFFFFF
            to.ReadTotalTimeoutMultiplier = 0xFFFFFFFF
            to.ReadTotalTimeoutConstant = 0
            to.WriteTotalTimeoutMultiplier = 0
            to.WriteTotalTimeoutConstant = 5000
            if not _kernel32.SetCommTimeouts(self._h, ctypes.byref(to)):
                self.close()
                raise PortError("设置读超时失败（%s）" % port)

            _kernel32.SetupComm(self._h, 8192, 8192)
            _kernel32.PurgeComm(self._h, _PURGE_RX | _PURGE_TX)
            self.is_open = True

        # -- 和 pyserial 对齐的几个属性 --
        @property
        def in_waiting(self):
            err = wintypes.DWORD(0)
            st = _COMSTAT()
            if not _kernel32.ClearCommError(self._h, ctypes.byref(err), ctypes.byref(st)):
                return 0
            return int(st.cbInQue)

        def write(self, data):
            data = bytes(data)
            if not data:
                return 0
            buf = ctypes.create_string_buffer(data, len(data))
            written = wintypes.DWORD(0)
            ok = _kernel32.WriteFile(self._h, buf, len(data),
                                     ctypes.byref(written), None)
            if not ok:
                raise PortError("写串口失败（Win32 错误码 %d）"
                                % ctypes.get_last_error())
            return int(written.value)

        def read(self, n=1):
            if n <= 0:
                return b""
            buf = ctypes.create_string_buffer(n)
            got = wintypes.DWORD(0)
            ok = _kernel32.ReadFile(self._h, buf, n, ctypes.byref(got), None)
            if not ok:
                return b""
            return buf.raw[:got.value]

        def flush(self):
            pass

        def reset_input_buffer(self):
            _kernel32.PurgeComm(self._h, _PURGE_RX)

        def close(self):
            if getattr(self, "is_open", False):
                self.is_open = False
                try:
                    _kernel32.CloseHandle(self._h)
                except Exception:
                    pass

        def __enter__(self):
            return self

        def __exit__(self, *a):
            self.close()


def list_ports():
    """列出本机所有串口名（Windows 读注册表，不需要装包）。"""
    names = []
    if sys.platform == "win32":
        try:
            import winreg
            key = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE,
                                 r"HARDWARE\DEVICEMAP\SERIALCOMM")
            i = 0
            while True:
                try:
                    _, value, _ = winreg.EnumValue(key, i)
                except OSError:
                    break
                names.append(str(value))
                i += 1
            winreg.CloseKey(key)
        except OSError:
            pass
    else:
        import glob
        names = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
    return sorted(set(names))


def open_port(port, baud):
    """打开串口。优先 pyserial，没有就用 Win32 直连（Windows）。"""
    try:
        return _open_pyserial(port, baud)
    except ImportError:
        pass
    except Exception as exc:                      # pyserial 装了但打不开
        raise PortError("打不开串口 %s：%s" % (port, exc))

    if sys.platform == "win32":
        return Win32Serial(port, baud)
    raise PortError("没装 pyserial，且当前系统不是 Windows，无法打开串口。"
                    "请先运行：python -m pip install pyserial")
