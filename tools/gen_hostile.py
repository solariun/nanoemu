#!/usr/bin/env python3
# arduinoEmu - writes tests/hostile/*.elf: malformed ELF files that once crashed or hung the loaders (spec §8.6).
# tests/test_hostile.cpp loads each and checks that the load ends with a bounded result.
#   python3 tools/gen_hostile.py [out_dir]
import struct, sys
out = sys.argv[1] if len(sys.argv) > 1 else "tests/hostile"
def elf(sections, phdrs=b'', phnum=0, machine=40, extra=b''):
    # sections: list of (name, type, flags, off, size, link, data or None) ; data appended
    shstr = b'\0' + b''.join(n.encode()+b'\0' for n,*_ in sections) + b'.shstrtab\0'
    hdr_size = 52
    body = bytearray(b'\0'*hdr_size)
    body += phdrs
    names = {}; pos = 1
    for n,*_ in sections: names[n]=pos; pos += len(n)+1
    shstr_name = pos
    fixed = []
    for (n,t,fl,off,sz,link,data) in sections:
        if data is not None:
            off = len(body); sz = len(data); body += data
        fixed.append((names[n],t,fl,off,sz,link))
    so = len(body); body += shstr
    fixed.append((shstr_name,3,0,so,len(shstr),0))
    fixed.insert(0,(0,0,0,0,0,0))
    shoff = len(body)
    for (nm,t,fl,off,sz,link) in fixed:
        body += struct.pack('<10I', nm,t,fl,0,off,sz,link,0,1,0)
    body[0:4]=b'\x7fELF'; body[4]=1; body[5]=1; body[6]=1
    struct.pack_into('<HHI', body, 16, 2, machine, 1)
    struct.pack_into('<III', body, 28, 52 if phnum else 0, shoff, 0)
    struct.pack_into('<HHHHHH', body, 40, 52, 32, phnum, 40, len(fixed), len(fixed)-1)
    return bytes(body)+extra
w = lambda name, b: open(out+'/'+name,'wb').write(b)
# 1. PT_LOAD whose first ALLOC section offset is past EOF
ph = struct.pack('<8I', 1, 0, 0, 0, 0x10000000, 0x10000000, 5, 4)
w('fw_secpast.elf', elf([('.text',1,2,0x5000000,0x10,0,None)], ph, 1))
# 2. many overlapping PT_LOAD headers with phentsize 0 -> memory blow-up
big = elf([], struct.pack("<8I", 1, 0, 0, 0, 0xFFFF, 0xFFFF, 5, 4), 1, extra=b'\0'*(1<<16))
b2 = bytearray(big); struct.pack_into('<HH', b2, 42, 0, 0xFFFF); w('fw_phes0.elf', bytes(b2))
# 3. .debug_line with type NOBITS and offset far outside the file
w('dbg_nobits.elf', elf([('.debug_line',8,0,0x7FFFFFF0,0x100,0,None)]))
# 4. .debug_line v4 whose op0 length is a huge uleb (r.p + l wraps backwards) -> infinite loop
def lineprog(prog, ver=4, extra_hdr=b''):
    hdr = struct.pack('<BBbBB', 1, 1, -5, 14, 13) + bytes([0,1,1,1,1,0,0,0,1,0,0,1]) + b'\0' + b'a.c\0\0\0\0' + b'\0'
    if ver == 4: hdr = struct.pack('<BBBbBB', 1, 1, 1, -5, 14, 13) + bytes([0,1,1,1,1,0,0,0,1,0,0,1]) + b'\0' + b'a.c\0\0\0\0' + b'\0'
    body = struct.pack('<H', ver) + struct.pack('<I', len(hdr)) + hdr + prog
    return struct.pack('<I', len(body)) + body
neg = (1<<64) - 11
def uleb(v):
    o=bytearray()
    while True:
        b=v&0x7f; v>>=7
        if v: o.append(b|0x80)
        else: o.append(b); return bytes(o)
prog = b'\x00' + uleb(neg) + b'\x01'
w('dbg_lineloop.elf', elf([('.debug_line',1,0,0,0,0,lineprog(prog))]))
# 5. v5 line table with directory_entry_format_count = 0 and a huge directories_count
hdr5 = struct.pack('<BBBbBB', 1, 1, 1, -5, 14, 13) + bytes([0,1,1,1,1,0,0,0,1,0,0,1]) + b'\x00' + uleb((1<<62))
body = struct.pack('<H', 5) + bytes([4,0]) + struct.pack('<I', len(hdr5)) + hdr5 + b'\x01'*16
w('dbg_v5nf0.elf', elf([('.debug_line',1,0,0,0,0,struct.pack('<I', len(body)) + body)]))
# 6. many PT_LOAD headers, each loading the whole 64 KB file: 600 copies would be about 38 MB
ph = struct.pack('<8I', 1, 0, 0, 0, 0x10000, 0x10000, 5, 4) * 600
b6 = bytearray(elf([], ph, 600, extra=b'\0' * (1 << 16)))
w('fw_manyload.elf', bytes(b6))
