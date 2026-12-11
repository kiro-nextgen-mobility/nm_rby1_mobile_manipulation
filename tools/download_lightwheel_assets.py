"""Fetch selected assets from Lightwheel's official public ZIP using HTTP ranges.

Example: python -m tools.download_lightwheel_assets --asset Refrigerator031 --asset Sink054 --asset Door012
Sources: https://github.com/LightwheelAI/Lightwheel-simready-asset
License: CC BY-NC 4.0; retain attribution and lightwheel_ scene naming.
Only downloads data; never runs downloaded code or changes the active scene.
"""
import argparse,io,json,re,zipfile,hashlib
from pathlib import Path
import requests
from requests.adapters import HTTPAdapter
from urllib3.util.retry import Retry
import zlib
FILE_ID='1S1W-vDNvsOOQU0qViEax_QS0zr0zGLfX'
REPO='https://github.com/LightwheelAI/Lightwheel-simready-asset'
class RemoteArchive(io.RawIOBase):
    def __init__(self):
        self.session=requests.Session();self.pos=0
        self.session.mount('https://',HTTPAdapter(max_retries=Retry(total=3,backoff_factor=.5,status_forcelist=[429,500,502,503,504])))
        response=self.session.get('https://drive.google.com/uc',params={'export':'download','id':FILE_ID},timeout=30);response.raise_for_status()
        self.params=dict(re.findall(r'name="([^"]+)" value="([^"]+)"',response.text))
        if self.params.get('id')!=FILE_ID:raise RuntimeError('Public download form not found')
        self.url='https://drive.usercontent.google.com/download'
        with self.session.get(self.url,params=self.params,headers={'Range':'bytes=0-0'},stream=True,timeout=30) as probe:
            probe.raise_for_status()
            if probe.status_code!=206:raise RuntimeError('Server does not support selective range downloads')
            self.size=int(probe.headers['Content-Range'].split('/')[-1])
    def seekable(self):return True
    def readable(self):return True
    def tell(self):return self.pos
    def seek(self,offset,whence=0):
        self.pos=(0 if whence==0 else self.pos if whence==1 else self.size)+offset
        return self.pos
    def read(self,n=-1):
        n=min(n if n>=0 else self.size-self.pos,self.size-self.pos)
        if n<=0:return b''
        response=self.session.get(self.url,params=self.params,headers={'Range':f'bytes={self.pos}-{self.pos+n-1}'},timeout=90)
        response.raise_for_status()
        if response.status_code!=206 or len(response.content)!=n:raise RuntimeError('Unexpected range response')
        self.pos+=n;return response.content

def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--asset',action='append',required=True);parser.add_argument('--dest',type=Path,default=Path.home()/'isaacsim_assets/External/Lightwheel');args=parser.parse_args()
    archive=RemoteArchive();z=zipfile.ZipFile(archive);records=[]
    for name in args.asset:
        if not re.fullmatch(r'[A-Za-z0-9_]+',name):raise ValueError('Invalid asset name')
        # Prefer standalone manipulation models; Door012 is bundled with KitchenRoom.
        prefixes=[f'Lightwheel_OpenSource/Manipulation/{name}/',f'Lightwheel_OpenSource/Locomotion/KitchenRoom/{name}/']
        prefix=next((p for p in prefixes if any(i.filename.startswith(p) and not i.is_dir() for i in z.infolist())),None)
        if prefix is None:raise FileNotFoundError(name)
        for entry in z.infolist():
            if not entry.filename.startswith(prefix) or entry.is_dir():continue
            relative=Path(entry.filename[len(prefix):])
            if relative.is_absolute() or '..' in relative.parts:raise ValueError('Unsafe archive path')
            path=args.dest/name/relative;path.parent.mkdir(parents=True,exist_ok=True)
            data=path.read_bytes() if path.exists() else b''
            if len(data)!=entry.file_size or zlib.crc32(data)!=entry.CRC:
                data=z.read(entry);temporary=path.with_suffix(path.suffix+'.part');temporary.write_bytes(data);temporary.replace(path)
            records.append({'asset':name,'file':str(path.relative_to(args.dest)),'bytes':len(data),'sha256':hashlib.sha256(data).hexdigest()})
        print('Downloaded',name,flush=True)
    for filename in ('README.md','LICENSE'):
        r=archive.session.get(f'https://raw.githubusercontent.com/LightwheelAI/Lightwheel-simready-asset/main/{filename}',timeout=30);r.raise_for_status();(args.dest/filename).write_bytes(r.content)
    manifest={'source':REPO,'download_id':FILE_ID,'archive_bytes':archive.size,'license':'CC BY-NC 4.0','scene_name_prefix':'lightwheel_','files':records}
    (args.dest/'download_manifest.json').write_text(json.dumps(manifest,indent=2));print('Saved',len(records),'files to',args.dest)
if __name__=='__main__':main()
