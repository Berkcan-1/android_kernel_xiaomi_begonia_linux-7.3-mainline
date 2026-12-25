#!/usr/bin/env python3
import hashlib, os, struct, subprocess, gzip
from pathlib import Path
here = Path(__file__).resolve().parent
def sha(b):
    return hashlib.sha256(b).hexdigest()
def run(*args):
    subprocess.run(args, check=True)
def align(x, n):
    return (x+n-1)//n*n

old = (here.parent/"inputs"/"lineage-boot.img").read_bytes()
if sha(old) != '46510679e41314be0ec6856f9683296699c0d1fced080cd903caaf629c0071f0':
    raise SystemExit('Unexpected Lineage boot image')
kernel = (Path(os.environ['B'])/'arch/arm64/boot/Image').read_bytes()
off, size, flags = struct.unpack_from('<QQQ',kernel,8)
assert off == 0 and size >= len(kernel) and kernel[56:60] == b'ARMd'
# LK enters at 0x40080000. A single B instruction preserves x0 (FDT).
pad = 0x180000
assert 0x40080000 + pad + size < 0x47c80000
prefix = struct.pack('<IIQQQ24x4sI',0x14000000 | (pad//4),0,0x80000,
                     size+pad,flags,b'ARMd',0)
img = prefix.ljust(pad,b'\0') + kernel
Path('Image.lk').write_bytes(img)
name='novatek_nt36672a_g7_fw01.bin'
fw=(here/name).read_bytes()
if sha(fw)!='0b57dd62863f0f20ea285263a667af3fdd86f48473e23ac638efeba5c8f6ad03':
    raise ValueError('Wrong CSOT firmware')
Path(name).write_bytes(fw)
Path('extra.list').write_text('dir /lib 0755 0 0\ndir /lib/firmware 0755 0 0\n'+f'file /lib/firmware/{name} {name} 0644 0 0\n')
extra = subprocess.check_output([str(Path(os.environ['B'])/'usr/gen_init_cpio'),'-t','0','extra.list'])
page = 2048
k,addr,r = struct.unpack_from('<III',old,8)
pos = page+align(k,page)
stock = old[pos:pos+r]
dt = pos+align(r,page)
dtb = old[dt:dt+struct.unpack_from('<I',old,1648)[0]]
assert sha(dtb)=='46f55ef9f8fff23cf47478bdd177a04f10684fc52a5ddb9640005aaed60d5f89'
# Keep the original Lineage /init byte-for-byte. Only the fstab text
# changes within its existing newc entry. No format fallback on failure.
def boot_files(raw):
    off=0
    while raw[off:off+6]==b'070701':
        fields=[int(raw[off+6+8*i:off+14+8*i],16) for i in range(13)]
        size=fields[6]
        length=fields[11]
        path=raw[off+110:off+109+length].decode()
        start=align(off+110+length,4)
        if path=='TRAILER!!!': break
        yield path, (start,start+size)
        off=align(start+size,4)
raw=gzip.decompress(stock)
files=dict(boot_files(raw))
assert 'begonia-init' not in files
st,en=files['fstab.mt6785']
table=raw[st:en].replace(b'/dev/block/platform/bootdevice/by-name/', b'/dev/block/by-name/')
table=table.replace(b',formattable', b'')
# data=journal and commit=1 are not fs_mgr flags; match live metadata's ordered mode.
table=table.replace(b'wait,data=journal,commit=1,check', b'wait,check')
assert b'fileencryption=aes-256-xts:aes-256-cts:v1' in table and b'formattable' not in table
assert len(table)<=en-st and table.endswith(b'\n')
raw=raw[:st]+table.ljust(en-st,b'\n')+raw[en:]
beg,fin=files['init']
assert raw[beg:fin]==gzip.decompress(stock)[beg:fin] and raw[beg:beg+4]==b'\x7fELF'
print('Unmodified Android /init SHA256',sha(raw[beg:fin]))
Path('fstab.mt6785').write_bytes(table)
ram=gzip.compress(raw+extra,mtime=0)
assert len(ram) < 0x4bc80000-0x47c80000
gz = gzip.compress(img,mtime=0)
head = bytearray(old[:page])
# Retain the LK and AVB parameters. Leave CPU count to PSCI and the device tree.
cmd=head[64:576].split(b'\0')[0]+b' loglevel=7 printk.devkmsg=on androidboot.hardware=mt6785 clk_ignore_unused fw_devlink=off'
assert len(cmd)<512
head[64:576]=cmd.ljust(512,b'\0')
struct.pack_into('<I',head,8,len(gz))
struct.pack_into('<I',head,16,len(ram))
h = hashlib.sha1()
payload = bytearray()
for blob in (gz,ram,b'',b'',dtb):
    h.update(blob)
    h.update(struct.pack('<I',len(blob)))
    payload += blob.ljust(align(len(blob),page),b'\0')
head[576:608] = h.digest().ljust(32,b'\0')
Path('boot.img').write_bytes(head+payload)
avb = Path(os.environ['AVB'])
assert sha(avb.read_bytes()) == 'e5a664a38db623da00f080219bc0ee60a640a9dc4a872803616fae4938ac749b'
run('python3',avb,'add_hash_footer','--image','boot.img','--partition_name','boot',
    '--partition_size',str(len(old)),'--hash_algorithm','sha256','--salt',sha(gz),
    '--prop','com.android.build.boot.os_version:16',
    '--prop','com.android.build.boot.fingerprint:Redmi/begonia/begonia:11/RP1A.200720.011/V12.5.8.0.RGGMIXM:user/release-keys')
run('python3',avb,'verify_image','--image','boot.img')
run('python3',here/'unpack_bootimg.py','--boot_img','boot.img','--out','verify')
for name,expected in [('kernel',gz),('ramdisk',ram),('dtb',dtb)]:
    assert (Path('verify')/name).read_bytes()==expected
assert Path('boot.img').stat().st_size == len(old)
