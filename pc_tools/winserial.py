"""Minimal Windows serial port (Bluetooth SPP COMx) using only ctypes - no pyserial needed."""
import ctypes
from ctypes import wintypes

k32 = ctypes.WinDLL('kernel32', use_last_error=True)
GENERIC_READ, GENERIC_WRITE, OPEN_EXISTING = 0x80000000, 0x40000000, 3
INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value
PURGE_RXCLEAR, PURGE_TXCLEAR = 0x0008, 0x0004


class DCB(ctypes.Structure):
    _fields_ = [('DCBlength', wintypes.DWORD), ('BaudRate', wintypes.DWORD), ('flags', wintypes.DWORD),
                ('wReserved', wintypes.WORD), ('XonLim', wintypes.WORD), ('XoffLim', wintypes.WORD),
                ('ByteSize', ctypes.c_ubyte), ('Parity', ctypes.c_ubyte), ('StopBits', ctypes.c_ubyte),
                ('XonChar', ctypes.c_char), ('XoffChar', ctypes.c_char), ('ErrorChar', ctypes.c_char),
                ('EofChar', ctypes.c_char), ('EvtChar', ctypes.c_char), ('wReserved1', wintypes.WORD)]


class COMMTIMEOUTS(ctypes.Structure):
    _fields_ = [('ReadIntervalTimeout', wintypes.DWORD), ('ReadTotalTimeoutMultiplier', wintypes.DWORD),
                ('ReadTotalTimeoutConstant', wintypes.DWORD), ('WriteTotalTimeoutMultiplier', wintypes.DWORD),
                ('WriteTotalTimeoutConstant', wintypes.DWORD)]


k32.CreateFileW.restype = wintypes.HANDLE
k32.CreateFileW.argtypes = [wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD, ctypes.c_void_p, wintypes.DWORD, wintypes.DWORD, wintypes.HANDLE]
k32.ReadFile.argtypes = [wintypes.HANDLE, ctypes.c_void_p, wintypes.DWORD, ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p]
k32.WriteFile.argtypes = [wintypes.HANDLE, ctypes.c_void_p, wintypes.DWORD, ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p]
k32.CloseHandle.argtypes = [wintypes.HANDLE]
k32.GetCommState.argtypes = k32.SetCommState.argtypes = [wintypes.HANDLE, ctypes.POINTER(DCB)]
k32.SetCommTimeouts.argtypes = [wintypes.HANDLE, ctypes.POINTER(COMMTIMEOUTS)]
k32.PurgeComm.argtypes = [wintypes.HANDLE, wintypes.DWORD]


class Serial:
    def __init__(self, port, baud=9600, read_timeout_ms=20):
        self.h = k32.CreateFileW('\\\\.\\' + port, GENERIC_READ | GENERIC_WRITE, 0, None, OPEN_EXISTING, 0, None)
        if self.h in (None, INVALID_HANDLE_VALUE):
            raise OSError('cannot open %s (error %d) - is the car on and paired?' % (port, ctypes.get_last_error()))
        d = DCB(); d.DCBlength = ctypes.sizeof(DCB)
        k32.GetCommState(self.h, ctypes.byref(d))
        d.BaudRate, d.ByteSize, d.Parity, d.StopBits = baud, 8, 0, 0
        d.flags = 0x0001 | (1 << 4)          # fBinary, DTR enable; no flow control, no parity check
        if not k32.SetCommState(self.h, ctypes.byref(d)):
            self.close(); raise OSError('SetCommState failed on %s' % port)
        t = COMMTIMEOUTS(0xFFFFFFFF, 0, read_timeout_ms, 0, 500)   # read returns what arrived within read_timeout_ms
        k32.SetCommTimeouts(self.h, ctypes.byref(t))
        k32.PurgeComm(self.h, PURGE_RXCLEAR | PURGE_TXCLEAR)

    def read(self, n=256):
        buf = ctypes.create_string_buffer(n); got = wintypes.DWORD(0)
        if not k32.ReadFile(self.h, buf, n, ctypes.byref(got), None):
            raise OSError('read failed (error %d)' % ctypes.get_last_error())
        return buf.raw[:got.value]

    def write(self, data):
        done = wintypes.DWORD(0)
        if not k32.WriteFile(self.h, data, len(data), ctypes.byref(done), None):
            raise OSError('write failed (error %d)' % ctypes.get_last_error())
        return done.value

    def close(self):
        if self.h not in (None, INVALID_HANDLE_VALUE):
            k32.CloseHandle(self.h); self.h = None
