"""Stream only the Isaac Sim window pixels, even when another app covers it.
Uses the XComposite backing pixmap, cropped to the simulator viewport.
"""
import argparse,ctypes,re,subprocess,sys,time
from tools.context import PROJECT_ROOT, RUNTIME_DIR


def window_size():
    """Read the current Isaac client dimensions instead of assuming a layout."""
    listing=subprocess.check_output(['xwininfo','-root','-tree'],text=True)
    match=re.search(r'(0x[0-9a-f]+) "Isaac Sim Python [^"]+"',listing)
    if not match:raise RuntimeError('Isaac Sim window unavailable')
    info=subprocess.check_output(['xwininfo','-id',match[1]],text=True)
    return tuple(int(re.search(r'\b'+key+r':\s+(\d+)',info).group(1))//2*2 for key in ('Width','Height'))


def main():
    args=argparse.ArgumentParser(description=__doc__)
    args.add_argument('--crop',nargs=4,type=int,default=[50,65,656,620],metavar=('X','Y','WIDTH','HEIGHT'))
    opts=args.parse_args();left,top,width,height=opts.crop
    if min(left,top)<0 or min(width,height)<1:raise ValueError('Invalid capture rectangle')
    x=ctypes.CDLL('libX11.so.6');c=ctypes.CDLL('libXcomposite.so.1')
    p=ctypes.c_void_p;u=ctypes.c_ulong;i=ctypes.c_int
    listing=subprocess.check_output(['xwininfo','-root','-tree'],text=True)
    match=re.search(r'(0x[0-9a-f]+) "Isaac Sim Python [^"]+"',listing)
    if not match:raise RuntimeError('Isaac Sim window unavailable')
    window=int(match[1],16)
    x.XOpenDisplay.restype=p;d=x.XOpenDisplay(None)
    c.XCompositeRedirectWindow.argtypes=[p,u,i];c.XCompositeRedirectWindow(d,window,0)
    x.XSync.argtypes=[p,i];x.XSync(d,0)
    c.XCompositeNameWindowPixmap.argtypes=[p,u];c.XCompositeNameWindowPixmap.restype=u
    pix=c.XCompositeNameWindowPixmap(d,window)
    class XImage(ctypes.Structure):
     _fields_=[('width',i),('height',i),('xoffset',i),('format',i),('data',p),('byte_order',i),('bitmap_unit',i),('bitmap_bit_order',i),('bitmap_pad',i),('depth',i),('bytes_per_line',i),('bits_per_pixel',i),('red_mask',u),('green_mask',u),('blue_mask',u)]
    x.XGetImage.argtypes=[p,u,i,i,ctypes.c_uint,ctypes.c_uint,u,i];x.XGetImage.restype=ctypes.POINTER(XImage)
    x.XDestroyImage.argtypes=[ctypes.POINTER(XImage)]
    start=time.monotonic();frame=0
    try:
     while True:
      im=x.XGetImage(d,pix,left,top,width,height,0xffffffff,2);a=im.contents
      if a.bits_per_pixel!=32 or a.bytes_per_line!=width*4:raise RuntimeError('Unexpected pixel format')
      data=ctypes.string_at(a.data,a.bytes_per_line*a.height);x.XDestroyImage(im)
      sys.stdout.buffer.write(data);sys.stdout.buffer.flush();frame+=1
      time.sleep(max(0.,start+frame/20-time.monotonic()))
    except BrokenPipeError:pass


if __name__ == '__main__':
    main()
