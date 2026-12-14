"""Read selected primitive uORB fields from PX4 SITL ULog records."""
from pathlib import Path
import struct
import re

TYPES={'uint64_t':'Q','int64_t':'q','uint32_t':'I','int32_t':'i','float':'f','double':'d','bool':'?','int8_t':'b','uint8_t':'B','int16_t':'h','uint16_t':'H','char':'c'}

def records(path,topics):
    formats={}
    active={}
    with Path(path).open('rb') as f:
        if not f.read(16).startswith(b'ULog'):
            raise ValueError(path)
        while header:=f.read(3):
            size,kind=struct.unpack('<Hc',header)
            data=f.read(size)
            if kind==b'F':
                name,layout=data.decode().split(':',1)
                formats[name]=layout
            elif kind==b'A':
                index,mid=struct.unpack_from('<BH',data)
                name=data[3:].decode().strip('\x00')
                if index or name not in topics:
                    continue
                names=[]
                fmt='<'
                for item in formats[name].split(';'):
                    if not item or '_padding' in item:
                        continue
                    typename,key=item.split()
                    count=re.search(r'\[(\d+)\]',typename)
                    n=int(count[1]) if count else 1
                    fmt+=TYPES[typename.split('[')[0]]*n
                    names.extend([key] if n==1 else [f'{key}_{i}' for i in range(n)])
                active[mid]=(name,names,struct.Struct(fmt))
            elif kind==b'D':
                mid=struct.unpack_from('<H',data)[0]
                if mid in active:
                    name,names,unpack=active[mid]
                    yield name,dict(zip(names,unpack.unpack_from(data,2)))
