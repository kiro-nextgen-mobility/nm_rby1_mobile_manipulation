"""Single-writer latest-frame RGB-D transport using host-shared RAM.
Odd/even generation guards readers against mixed RGB/depth/metadata frames.
"""
import json,mmap,os,struct,time
from pathlib import Path
import numpy as np
HEADER=16384
SCHEMA=1

class RGBDWriter:
    def __init__(self,path,shape):
        self.path=Path(path);self.shape=tuple(shape);self.depth_shape=self.shape[:2];self.sequence=0
        self.size=HEADER+int(np.prod(self.shape))+4*int(np.prod(self.depth_shape))
        self.fd=os.open(self.path,os.O_CREAT|os.O_RDWR,0o666);os.fchmod(self.fd,0o666);os.ftruncate(self.fd,self.size)
        self.buffer=mmap.mmap(self.fd,self.size);struct.pack_into('<Q',self.buffer,0,0)
        self.session=f'{os.getpid()}-{time.time_ns()}'
    def publish(self,rgb,depth,metadata):
        rgb=np.ascontiguousarray(rgb,dtype=np.uint8);depth=np.ascontiguousarray(np.squeeze(depth),dtype=np.float32)
        if rgb.shape!=self.shape or depth.shape!=self.depth_shape:raise ValueError('RGB-D shape mismatch')
        meta=dict(metadata,schema=SCHEMA,session=self.session,rgb_shape=list(rgb.shape),depth_shape=list(depth.shape),rgb_dtype='uint8',depth_dtype='float32',publish_wall_time_s=time.time())
        payload=json.dumps(meta,ensure_ascii=False).encode()
        if len(payload)>HEADER-16:raise ValueError('RGB-D header overflow')
        self.sequence+=2;struct.pack_into('<Q',self.buffer,0,self.sequence-1)
        struct.pack_into('<I',self.buffer,8,len(payload));self.buffer[16:16+len(payload)]=payload
        self.buffer[HEADER:HEADER+rgb.nbytes]=rgb.tobytes();self.buffer[HEADER+rgb.nbytes:]=depth.tobytes()
        struct.pack_into('<Q',self.buffer,0,self.sequence)
        return self.sequence
    def close(self):self.buffer.close();os.close(self.fd)

class RGBDReader:
    def __init__(self,path,max_age_s=1.):
        self.path=Path(path);self.fd=os.open(self.path,os.O_RDONLY);self.buffer=mmap.mmap(self.fd,0,access=mmap.ACCESS_READ)
        self.max_age_s=max_age_s;self.last_identity=None;self.inode=os.fstat(self.fd).st_ino
    def latest(self):
        if self.path.stat().st_ino!=self.inode:raise RuntimeError('RGB-D writer replaced; reopen reader')
        for _ in range(8):
            seq=struct.unpack_from('<Q',self.buffer,0)[0]
            if not seq or seq%2:continue
            length=struct.unpack_from('<I',self.buffer,8)[0]
            if not 0<length<HEADER-16:continue
            try:meta=json.loads(self.buffer[16:16+length])
            except (ValueError,UnicodeDecodeError):continue
            if meta.get('schema')!=SCHEMA:raise ValueError('Unknown RGB-D schema')
            shape=tuple(meta['rgb_shape']);dshape=tuple(meta['depth_shape']);nr=int(np.prod(shape));nd=int(np.prod(dshape))
            if len(shape)!=3 or shape[2]!=3 or dshape!=shape[:2] or HEADER+nr+nd*4!=len(self.buffer):raise ValueError('Invalid RGB-D frame bounds')
            rgb=np.frombuffer(self.buffer,np.uint8,nr,HEADER).reshape(shape).copy();depth=np.frombuffer(self.buffer,np.float32,nd,HEADER+nr).reshape(dshape).copy()
            if seq!=struct.unpack_from('<Q',self.buffer,0)[0]:continue
            identity=(meta['session'],seq)
            if identity==self.last_identity:return None
            age=time.time()-meta['publish_wall_time_s']
            if age<0 or age>self.max_age_s:raise RuntimeError('RGB-D frame stale')
            self.last_identity=identity;meta['transport_age_ms']=age*1000
            return rgb,depth,meta
        return None
    def close(self):self.buffer.close();os.close(self.fd)
