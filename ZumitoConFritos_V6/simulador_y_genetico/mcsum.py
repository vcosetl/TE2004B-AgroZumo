import sys,re,statistics as st
# lee lineas de mc.sh desde stdin; resume FINISHED / fallos, tiempo, d_barn
n=0;ok=0;T=[];D=[]
for l in sys.stdin:
    if 'seed=' not in l: continue
    n+=1
    m=re.search(r'FINISHED \(([\d.]+) s\).*?d_barn(\d)=\s*([\d.]+)',l)
    if m and 'FINISHED' in l: 
        ok+=1;T.append(float(m.group(1)))
        for mm in re.finditer(r'd_barn(\d)=\s*([\d.]+)',l): pass
        dd=[float(x) for x in re.findall(r'd_barn\d=\s*([\d.]+)',l)]
        D.append(min(dd))
print(f"n={n} ok={ok} T={st.mean(T):.1f}+-{(st.pstdev(T) if len(T)>1 else 0):.1f} peor={max(T):.1f}  d_barn mean={st.mean(D):.1f} max={max(D):.0f}" if T else f"n={n} ok=0")
