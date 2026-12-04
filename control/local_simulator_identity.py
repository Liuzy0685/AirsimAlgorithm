"""Read-only Windows IPv4 listener ownership; unknown means no history reuse.

Uses GetExtendedTcpTable / GetProcessTimes, documented by Microsoft Learn:
https://learn.microsoft.com/windows/win32/api/iphlpapi/nf-iphlpapi-getextendedtcptable
https://learn.microsoft.com/windows/win32/api/processthreadsapi/nf-processthreadsapi-getprocesstimes
This identifies a local server process, not an in-process simulator reset.
"""
import os
import socket
import struct


def _listener_pids(table,port):
    if len(table)<4:raise ValueError('truncated TCP table')
    count=struct.unpack_from('<I',table)[0]
    if 4+count*24>len(table):raise ValueError('truncated TCP rows')
    pids=set()
    for index in range(count):
        state,address,local_port,_,_,pid=struct.unpack_from('<IIIIII',table,4+index*24)
        if (state==2 and address in (0,int.from_bytes(socket.inet_aton('127.0.0.1'),'little'))
                and socket.ntohs(local_port&0xffff)==port and pid>0):pids.add(pid)
    return pids


def valid_identity(value):
    return (isinstance(value,dict) and set(value)=={'port','pid','process_start_filetime'}
        and type(value['port']) is int and value['port']==41451
        and type(value['pid']) is int and value['pid']>0
        and type(value['process_start_filetime']) is int and value['process_start_filetime']>0)


def local_simulator_identity(port=41451):
    if os.name!='nt' or type(port) is not int or not 1<=port<=65535:return None
    try:
        import ctypes
        from ctypes import wintypes as w
        api=ctypes.WinDLL('iphlpapi',use_last_error=True)
        table=api.GetExtendedTcpTable
        table.argtypes=[ctypes.c_void_p,ctypes.POINTER(w.ULONG),w.BOOL,w.ULONG,ctypes.c_int,w.ULONG]
        table.restype=w.DWORD
        def owners():
            size=w.ULONG()
            result=table(None,ctypes.byref(size),False,socket.AF_INET,3,0)
            if result not in (0,122):return set()
            for _ in range(3):
                if not 4<=size.value<=16*1024*1024:return set()
                buffer=ctypes.create_string_buffer(size.value)
                result=table(buffer,ctypes.byref(size),False,socket.AF_INET,3,0)
                if result==0:return _listener_pids(buffer.raw,port)
                if result!=122:return set()
            return set()
        pids=owners()
        if len(pids)!=1:return None
        pid=next(iter(pids))
        kernel=ctypes.WinDLL('kernel32',use_last_error=True)
        kernel.OpenProcess.argtypes=[w.DWORD,w.BOOL,w.DWORD];kernel.OpenProcess.restype=w.HANDLE
        kernel.CloseHandle.argtypes=[w.HANDLE];kernel.CloseHandle.restype=w.BOOL
        kernel.GetProcessTimes.argtypes=[w.HANDLE]+[ctypes.POINTER(w.FILETIME)]*4
        kernel.GetProcessTimes.restype=w.BOOL
        kernel.GetExitCodeProcess.argtypes=[w.HANDLE,ctypes.POINTER(w.DWORD)]
        kernel.GetExitCodeProcess.restype=w.BOOL
        handle=kernel.OpenProcess(0x1000,False,pid)
        if not handle:return None
        try:
            creation,exit_time,kernel_time,user_time=(w.FILETIME() for _ in range(4))
            if not kernel.GetProcessTimes(handle,ctypes.byref(creation),ctypes.byref(exit_time),
                                          ctypes.byref(kernel_time),ctypes.byref(user_time)):return None
            status=w.DWORD()
            if not kernel.GetExitCodeProcess(handle,ctypes.byref(status)) or status.value!=259:return None
            if owners()!=pids:return None
            started=(creation.dwHighDateTime<<32)|creation.dwLowDateTime
            return dict(port=port,pid=pid,process_start_filetime=started) if started>0 else None
        finally:kernel.CloseHandle(handle)
    except (OSError,ValueError,AttributeError,ImportError):return None
