"""7.16-inch companion figure. Input: height_windows.py from four LibraryF
recordings, no direct edits or smoothing. Profiles join the 15th percentile
of each consecutive cell. Right-hand chart is a complete empirical CDF,
not a fitted cumulative model. No stochastic plotting or resampling.
"""
import json,sys,os
from pathlib import Path as P
import numpy as np
os.environ.setdefault("MPLCONFIGDIR",str(P('charts/font-cache').resolve()))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.font_manager import FontProperties
from matplotlib.patches import Rectangle
matplotlib.rcParams.update({'pdf.fonttype':42,'ps.fonttype':42,'svg.fonttype':'path','axes.linewidth':.62,'axes.unicode_minus':False,'font.size':7.3,'svg.hashsalt':'library-f-vertical'})
names=['LibraryAX','LibraryGradeX','LibraryPeerX10','LibraryPair31']
titles=['原厂版本','已发布版','公开方案 10','组合实验']
colors=['#647589','#166C84','#6B759B','#C74E0C']
markers=['s','D','^','o'];styles=['--','-', '-.', '-']
ink='#172D40';muted='#4B6274';rule='#D6E2E9'
first='#126681';again='#BA6318'
def draw(source,dest):
    d=json.loads(P(source).read_bytes())
    assert d['windows_s']==[[0,115],[824,950]] and d['axis']=='x'
    y0,y1=d['fixed_range_m']
    N=d['cells'];assert N>=30
    series=[d['entries'][key]for key in names]
    edges=np.array(d['edges_m']);loc=.5*(edges[:-1]+edges[1:])
    assert len(loc)>=2 and np.allclose(np.diff(edges),.75)
    raw=np.abs(np.diff(np.asarray(series[0]['low_m']),axis=0))[0]*100
    yspan=max(max(abs(np.diff(np.array(r['low_m']),axis=0)[0]))*100 for r in series[1:])
    gap_ceiling=max(5,int(np.ceil(yspan+.02)))
    lo=min(-3,int(np.floor(min(z for r in series for a in r['low_m']for z in a))))
    hi=max(0,int(np.ceil(max(z for r in series for a in r['low_m']for z in a))))
    hud=[FontProperties(fname=os.environ.get(k,path))for k,path in [('CJK_REGULAR','C:/Windows/Fonts/msyh.ttc'),('CJK_BOLD','C:/Windows/Fonts/msyhbd.ttc')]]
    W=515.52;H=470.
    fig=plt.figure(figsize=(W/72,H/72),facecolor='white')
    def note(x,y,txt,sz=7.5,bold=False,col=ink,pos='left'):
        return fig.text(x/W,1-y/H,txt,fontproperties=hud[int(bold)],fontsize=sz,color=col,ha=pos,va='center')
    def box(x,y,w,h,color):
        fig.patches.append(Rectangle((x/W,1-(y+h)/H),w/W,h/H,transform=fig.transFigure,linewidth=0,facecolor=color,zorder=-4))
    def sample(x,y,col,style,m,length=17):
        fig.lines.append(Line2D([x/W,(x+length/2)/W,(x+length)/W],[1-y/H]*3,linewidth=1.12,
            transform=fig.transFigure,color=col,marker=m,linestyle=style,markevery=[1],
            markersize=3.6,markerfacecolor='white',markeredgewidth=.9))
    def axis(x,y,w,h,tag):
        a=fig.add_axes([x/W,1-(y+h)/H,w/W,h/H]);a.set_gid(tag)
        a.tick_params(colors=muted,labelsize=6.65,width=.6,length=2.4,pad=2.2)
        a.spines[['top','right']].set_visible(False)
        for o in ['left','bottom']:a.spines[o].set_color('#91A7B8')
        a.grid(axis='y',color='#DBE5EC',linewidth=.46)
        a.set_axisbelow(True)
        return a
    note(13,14,'LibraryF   弯道两次经过的高度差',11,True)
    note(502,15,f'M20   /   同一份录制   /   {N} 个共有格',7.35,False,muted,'right')
    box(13,27,489,.7,rule)
    note(13,41,'(a)   同一剖面的低层高度  z（m）',8.6,True)
    sample(276,41,first,'-','o');note(298,41,'首次  0–115 秒',7.1,False,muted)
    sample(380,41,again,'--','^');note(402,41,'再次  824–950 秒',7.1,False,muted)
    for j,r in enumerate(series):
        left=34+120*j;center=left+50
        note(center,60,titles[j],8.4,True,colors[j],'center')
        a=axis(left,72,100,65,'section-'+names[j])
        for i,(color,marker,ls)in enumerate([(first,'o','-'),(again,'^','--')]):
            h=r['low_m'][i]
            assert len(h)==len(loc) and min(h)>=lo and max(h)<=hi
            a.plot(loc,h,linewidth=1.06,color=color,marker=marker,ms=2.45,markevery=(i,4),
                ls=ls,mfc='white',mew=.7)
        a.set_xlim(edges[0],edges[-1]);a.set_ylim(lo,hi)
        a.locator_params(axis='x',nbins=4);a.locator_params(axis='y',nbins=4)
        if j:a.tick_params(labelleft=False)
        note(center,159,'剖面 P90   %.2f cm'%(100*r['slice_p90_m']),7.05,False,muted,'center')
    note(W/2,174,f'横轴为 x 坐标（m）。固定 y 为 {y0:.2f} 至 {y1:.2f} m，沿 x 方向连续 {len(loc)} 格。',7.12,False,muted,'center')
    note(13,196,'(b)   剖面内的逐格高度差（cm）',8.45,True)
    note(271,196,'(c)   共有格的累计比例（%）',8.45,True)
    for j in range(4):
        x=63+j*107
        sample(x,214,colors[j],styles[j],markers[j])
        note(x+23,214,titles[j],7.4,False,muted)
    a=axis(34,228,204,74,'strip-gaps')
    b=axis(292,228,205,74,'cumulative-all-cells')
    for j,r in enumerate(series):
        low=np.array(r['low_m'])*100;delta=np.abs(np.diff(low,axis=0))[0]
        e=np.asarray(r['sorted_delta_m'])*100
        assert len(e)==N and np.all(e[:-1]<=e[1:])and .001<=min(e)and max(e)<200
        assert abs(np.quantile(e,.90)-100*r['p90_m'])<1.e-8
        assert int((e<=5.).sum())==r['below_5_cm']
        props=dict(color=colors[j],ls=styles[j],lw=1.03,marker=markers[j],mfc='white',ms=3.0,mew=.78)
        if j:
            assert delta.max()<gap_ceiling
            a.plot(loc,delta,markevery=(j-1,3),**props)
        b.step(np.r_[.001,e,200],np.r_[0,np.arange(1,N+1)*100./N,100],where='post',markevery=list(range(j*11+19,N-6,84)),**props)
    a.set(xlim=(edges[0],edges[-1]),ylim=(0,gap_ceiling))
    a.locator_params(axis='x',nbins=6);a.locator_params(axis='y',nbins=5)
    b.set_xscale('log')
    b.set(xlim=(.001,200),ylim=(0,102),yticks=[0,25,50,75,100],xticks=[.001,.01,.1,1,10,100],xticklabels=['0.001','0.01','0.1','1','10','100'])
    b.minorticks_off()
    note(136,325,'x 坐标（m）',7.15,False,muted,'center')
    note(394,325,'高度差（cm，对数刻度）',7.15,False,muted,'center')
    note(13,341,f'图 b 放大三种修正方案。原厂同一剖面的高差为 {raw.min():.2f} 至 {raw.max():.2f} cm。图 c 展示四个版本的全部共有格。',7.05,False,muted)
    box(13,353,489,16,'#EAF0F5')
    note(19,361,'(d)   全部共有格',7.5,True)
    columns=[159,258,356,453]
    for j,x in enumerate(columns):note(x,361,titles[j],7.5,True,colors[j],'center')
    for i,(label,key)in enumerate([('中位高差（cm）','p50_m'),('高差 P90（cm）','p90_m'),('高差 P99（cm）','p99_m'),('高差 ≤ 5 cm 的格数','below_5_cm')]):
        y=378+i*14.2
        if i%2==1:box(13,y-7,489,14,'#F4F8FA')
        note(19,y,label,7.25)
        for j,x in enumerate(columns):
            v=series[j][key];s='%.2f'%(v*100)if i<3 else f'{v} / {N}'
            note(x,y,s,7.45,False,ink,'center')
    note(13,442,'每格边长 0.75 m，高度取低层点的第 15 百分位，高差取两次高度之差的绝对值。5 cm 是描述用阈值。',7.04,False,muted)
    note(13,455,'全程轨迹只做一次三维刚体配准。公开方案 10 来自 wjq0825。图示反映内部一致性，未与外部真值比较。',7.04,False,muted)
    out=P('charts')/dest;out.mkdir(parents=True)
    for ext in ['png','svg','pdf']:fig.savefig(out/('Bend.'+ext),dpi=360,facecolor='white')
    fig.savefig(out/'preview.png',dpi=170)
    plt.close(fig)
if __name__=='__main__':draw(*sys.argv[1:])
