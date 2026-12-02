"""Reads FAT32/exFAT tables from a card image over HTTP ranges or a local file, and reports how each file is laid out."""
import json,urllib.request,re,struct,sys,time
B=1<<16
class Http:
    def __init__(s,i): s.i=i; s.c={}; s.n=0
    def get(s,a,n):
        q=urllib.request.Request('https://drive.usercontent.google.com/download?id=%s&export=download&confirm=t'%s.i,headers={'User-Agent':'Mozilla/5.0','Range':'bytes=%d-%d'%(a,a+n-1)})
        for k in range(4):
            try:
                r=urllib.request.urlopen(q,timeout=60)
                if r.status!=206: raise IOError('no range')
                s.size=int(r.headers['Content-Range'].split('/')[1]); d=r.read(); s.n+=len(d); return d
            except Exception as e:
                if k==3: raise
                time.sleep(2+3*k)
    def read(s,a,n):
        o=b''
        if n>4*B: return s.get(a,n)
        for k in range(a//B,(a+n-1)//B+1):
            if k not in s.c: s.c[k]=s.get(k*B,B)
            o+=s.c[k]
        return o[a%B:a%B+n]
def fs(d):
    m=d.read(0,512); st=0
    if m[3:11] not in (b'EXFAT   ',) and not (m[82:87]==b'FAT32'):
        st=struct.unpack('<I',m[454:458])[0]*512; m=d.read(st,512)
    if m[3:11]==b'EXFAT   ':
        fo,fl,ho,cc,rc=struct.unpack('<IIIII',m[80:100]); ss=1<<m[108]; cs=ss<<m[109]
        return dict(k='exfat',fat=st+fo*ss,flen=fl*ss,heap=st+ho*ss,cs=cs,n=cc,root=rc,st=st)
    if m[82:87]==b'FAT32':
        bps,spc,rs,nf=struct.unpack('<HBHB',m[11:17]); fz=struct.unpack('<I',m[36:40])[0]; rc=struct.unpack('<I',m[44:48])[0]; ts=struct.unpack('<I',m[32:36])[0]
        data=rs+nf*fz
        return dict(k='fat32',fat=st+rs*bps,flen=fz*bps,heap=st+data*bps,cs=spc*bps,n=(ts-data)//spc,root=rc,st=st,oem=m[3:11])
    raise ValueError('not FAT32/exFAT: %r'%m[3:11])
class Vol:
    def __init__(s,d):
        s.d=d; s.f=fs(d); s.fat=d.read(s.f['fat'],min(s.f['flen'],(s.f['n']+2)*4))
    def nx(s,c): return struct.unpack_from('<I',s.fat,c*4)[0]&(0x0fffffff if s.f['k']=='fat32' else 0xffffffff)
    def chain(s,c):
        o=[]; seen=set()
        while 2<=c<s.f['n']+2 and c not in seen: seen.add(c); o.append(c); c=s.nx(c)
        return o
    def off(s,c): return s.f['heap']+(c-2)*s.f['cs']
    def body(s,cl): return b''.join(s.d.read(s.off(c),s.f['cs']) for c in cl)
    def tree(s,c=None,path='',contig=0,depth=0):
        c=c or s.f['root']; cl=list(range(c,c+contig)) if contig else s.chain(c)
        b=s.body(cl[:64]); lfn=''; i=0
        while i+32<=len(b):
            e=b[i:i+32]; i+=32
            if s.f['k']=='fat32':
                if e[0]==0: break
                if e[11]==15:
                    t=(e[1:11]+e[14:26]+e[28:32]).decode('utf-16le','replace').split('\0')[0].replace('￿','')
                    lfn=t+lfn; continue
                dele=e[0]==0xE5; nm=lfn or (e[0:8].decode('latin1').strip()+'.'+e[8:11].decode('latin1').strip()).strip('.'); lfn=''
                if e[11]&8: continue
                fc=struct.unpack_from('<H',e,20)[0]<<16|struct.unpack_from('<H',e,26)[0]; sz=struct.unpack_from('<I',e,28)[0]
                if nm in ('.','..') or e[0]==0x2e: continue
                dr=bool(e[11]&16)
                yield (path+nm,sz,fc,dele,dr,False)
                if dr and not dele and depth<6: yield from s.tree(fc,path+nm+'/',0,depth+1)
            else:
                t=e[0]
                if t==0: break
                if t&0x7f==0x05:
                    n=e[1]; at=struct.unpack_from('<H',e,4)[0]; dr=bool(at&16); x=b[i:i+32*n]; i+=32*n
                    if len(x)<64 : continue
                    fl=x[1]; sz=struct.unpack_from('<Q',x,24)[0]; fc=struct.unpack_from('<I',x,20)[0]; nl=x[3]
                    nm=b''.join(x[32*k+2:32*k+32] for k in range(1,n)).decode('utf-16le','replace')[:nl]
                    dele=not t&0x80; nc=bool(fl&2)
                    yield (path+nm,sz,fc,dele,dr,nc)
                    if dr and not dele and depth<6: yield from s.tree(fc,path+nm+'/',(sz+s.f['cs']-1)//s.f['cs'] if nc else 0,depth+1)
    def runs(s,fc,sz,nc):
        need=(sz+s.f['cs']-1)//s.f['cs']
        if nc: return [(fc,need)]
        o=[]
        for c in s.chain(fc):
            if o and o[-1][0]+o[-1][1]==c: o[-1][1]+=1
            else: o.append([c,1])
        return [tuple(x) for x in o]
VID=re.compile(r'\.(mp4|mov|mts|m4v|insv|360)$',re.I)
def report(d,name):
    v=Vol(d); f=v.f; F=list(v.tree())
    live=[x for x in F if not x[3] and not x[4]]; dele=[x for x in F if x[3] and not x[4]]
    used=sum(1 for k in range(2,min(f['n']+2,len(v.fat)//4)) if v.nx(k))
    print('#',name,f['k'],f.get('oem',''),'cluster',f['cs'],'card %.1f GB'%(f['n']*f['cs']/1e9),'FAT-used %.1f GB'%(used*f['cs']/1e9),'files',len(live),'deleted entries',len(dele),'read %.1f MB'%(getattr(d,'n',0)/1e6))
    for p,sz,fc,_,_,nc in live:
        if VID.search(p): r=v.runs(fc,sz,nc); print('   ',p,'%.0f MB'%(sz/1e6),'pieces',len(r),[x for x in r[:6]] if len(r)>1 else 'at %d'%r[0][0] if r else 'empty')
    for p,sz,fc,_,_,nc in dele:
        if VID.search(p): print('    deleted',p,'%.0f MB'%(sz/1e6),fc)
    sys.stdout.flush(); return v,F
if __name__=='__main__':
    R=json.load(open('walk.json'))
    for t,r in R:
        for p,i in r:
            if re.search(r'\.001(\.img)?$',p) and not re.search(r'laptop|ssd|hard',p,re.I):
                try:
                    h=Http(i); h.get(0,512)
                except Exception: continue
                try: report(h,t.split('|')[0]+t.split('|')[-1]+p)
                except Exception as e: print('# ',t.split('|')[0]+t.split('|')[-1]+p,'-',repr(e)[:90],flush=True)
