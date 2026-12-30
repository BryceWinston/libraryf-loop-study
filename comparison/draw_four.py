"""LibraryF 7.16-inch four-way figure. Source files pairReg31A.json and
pairRead31A.json hold the measured plane intersections, dimensions, and
separate original-window diagnostics. No smoothing or random data. No raw
map or occupancy edit. The optional aggregate layer uses identical bins.
"""
import os,json,math,sys,hashlib
from pathlib import Path as P
import numpy as np
os.environ['MPLCONFIGDIR']=str(P('charts/font-cache').resolve())
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.patches import Rectangle
from matplotlib.lines import Line2D
from matplotlib.colors import LinearSegmentedColormap
matplotlib.rcParams.update({'pdf.fonttype':42,'ps.fonttype':42,'svg.fonttype':'path','axes.linewidth':.6,'axes.unicode_minus':False})
labels=['LibraryAX','LibraryGradeX','LibraryPeerX10','LibraryPair31']
titles=['原厂版本','已发布版','公开方案 10','组合实验']
cols=['#647589','#166C84','#6B759B','#C74E0C'];marks=['s','D','^','o'];ink='#172D40';muted='#4B6274'
styles=['--','-','-.','-']
def plot(dest,counts=None):
    g=json.loads(P('pairReg31A.json').read_bytes());q=json.loads(P('pairRead31A.json').read_bytes())
    assert g['input_digest']==q['input_sha256'] and g['config_digest']==q['config_sha256']
    block=next(k['records']for k in g['diagnostics']if k['axes']==3)
    data=[block[k]for k in labels]
    band=[x['band'][0]for x in data];road=[x['scale']['0.75']['common']['low_height_abs_m']for x in data]
    assert min(a['count']for a in road)>=q['setup']['min_shared_cells']and all(b['z_m']==[2,14]and b['valid']for b in band)
    assert len({a['count'] for a in road})==1
    size=road[0]['count']
    region=[q['results'][k]['outline']['bands']for k in labels]
    common=P(os.environ.get('CJK_REGULAR','C:/Windows/Fonts/msyh.ttc'))
    bold=P(os.environ.get('CJK_BOLD','C:/Windows/Fonts/msyhbd.ttc'))
    if not (common.is_file()and bold.is_file()):
        raise RuntimeError('Point CJK_REGULAR and CJK_BOLD at local Chinese fonts')
    plain=FontProperties(fname=str(common))
    heavy=FontProperties(fname=str(bold))
    W=515.52;H=448
    fig=plt.figure(figsize=(W/72,H/72),facecolor='white')
    def label(x,y,txt,size=7.8,wt=False,color=ink,ha='left'):
        fig.text(x/W,1-y/H,txt,fontproperties=heavy if wt else plain,fontsize=size,ha=ha,va='center',color=color)
    def line(x,y,right,tint='#D8E1E8',width=.6):
        fig.add_artist(Line2D([x/W,right/W],[1-y/H]*2,lw=width,color=tint,solid_capstyle='butt'))
    def shade(x,y,w,h,tint):
        fig.add_artist(Rectangle((x/W,1-(y+h)/H),w/W,h/H,fc=tint,ec='none',zorder=-2))
    label(13,15,'LibraryF  主楼轮廓与弯道回环对照',11.8,True)
    label(W-14,15,'M20    /    11,098 帧点云    /    213,167 帧 IMU',7,False,muted,'right')
    line(13,28,W-13,ink,.9)
    label(13,42,'A    同一坐标下的主楼轮廓',9,True)
    label(W-14,42,'三维刚体配准，保留原尺寸，选取高度 2 至 14 米的点',7.2,False,muted,'right')
    centers=[71.25+124.45*i for i in range(4)]
    grids=np.load(counts,allow_pickle=False)if counts else None
    if counts:
        assert grids['names'].tolist()==labels and list(grids['edges'])==[-17,119,-234,-98]
        assert str(grids['checksum'])==hashlib.sha256(P('pairReg31A.json').read_bytes()).hexdigest()
    pal=LinearSegmentedColormap.from_list('density',['#F8FAFC','#C6D6DF','#7193A6','#224760'])
    def down(y):return y+15
    for i,(name,b,c,clr)in enumerate(zip(titles,band,centers,cols)):
        label(c,59,name,8.3,True,clr,'center')
        a=fig.add_axes([(c-56)/W,1-177/H,112/W,112/H])
        a.set_xlim(-17,119);a.set_ylim(-234,-98)
        a.set_aspect('equal');a.set_facecolor('#F8FAFC')
        for sp in a.spines.values():sp.set_edgecolor('#D7E2EA')
        a.set_xticks([]);a.set_yticks([])
        if grids:
            hits=np.asarray(grids['density'][i],dtype=np.float64)
            a.imshow(np.log1p(hits),vmin=0,vmax=np.log1p(14),extent=[-17,119,-234,-98],origin='lower',interpolation='nearest',cmap=pal)
        else:
            for x in [0,50,100]:a.axvline(x,color='#DAE2E9',lw=.49)
            for y in [-218,-168,-118]:a.axhline(y,color='#DAE2E9',lw=.49)
        pts=np.array(b['corners']);loop=np.vstack((pts,pts[0]))
        assert len(pts)==4 and np.all((pts[:,0]>-17)&(pts[:,0]<119)&(pts[:,1]>-234)&(pts[:,1]<-98))
        a.plot(*loop.T,ls=styles[i],c=clr,lw=1.06,solid_capstyle='round')
        a.plot(*pts.T,ls='',marker=marks[i],markersize=3.35,mec=clr,mew=.75,mfc='white')
        k=int(np.argmax(np.abs(np.asarray(b['angles_deg'])-90.)))
        angle=abs(b['angles_deg'][k]-90.)
        assert abs(angle-b['largest_angle_error'])<.0001
        a.plot(*pts[k],ls='',marker=marks[i],markersize=4.3,mec=clr,mfc=clr)
        label(c,186,f'最大角差   {angle:.2f}°',8.2,True,clr,'center')
        if i==0:
            a.plot([40,60],[-165,-165],color=ink,lw=1.1,solid_capstyle='butt')
            a.text(50,-173,'20 m',fontsize=6.4,ha='center',va='center',color=ink)
    label(13,down(188),('灰蓝底图按 25 厘米网格统计点数，颜色越深点越多，14 个点以上用同一色。实心点标出拟合轮廓的最大角差。'if grids else '轮廓线由四面墙的拟合直线求交得到，实心点表示偏离直角最远的楼角。'),7.15,False,muted)
    line(13,down(199),W-13)
    label(13,down(212),'B    同一录包的测量结果',9,True)
    label(W-14,down(212),'角差、高差和残差越小越好，长短边比越接近 1 越好',7,False,muted,'right')
    def bandrow(k):return [r['band'][k]['largest_angle_error']for r in data]
    metrics=[('三维配准，2 至 14 米最大角差',bandrow(0),2,'°'),
       ('三维配准，1 至 18 米最大角差',bandrow(1),2,'°'),
       ('三维配准，4 至 12 米最大角差',bandrow(2),2,'°'),
       ('三维配准，最长边与最短边比',[r['length_ratio']for r in band],4,''),
       ('四面墙的分段残差 P90 均值',[r['p90_mean']for r in band],2,' 米'),
       ('弯道二次经过的高差 P90',[r['p90']*100 for r in road],2,' 厘米'),
       ('未配准，2 至 14 米最大角差',[a[0]['largest_angle_error']for a in region],2,'°'),
       ('未配准，1 至 18 米最大角差',[a[1]['largest_angle_error']for a in region],2,'°')]
    xs=[211.,293.,375.,457.];left=13;right=W-13
    shade(left,down(224),right-left,17,'#EAF0F5')
    label(17,down(232),'测量项目',7.55,True)
    for j,name in enumerate(titles):label(xs[j],down(232),name,7.5,True,cols[j],'center')
    for i,(name,row,digits,u)in enumerate(metrics):
        yy=down(250)+i*17
        if i==5:shade(left,yy-8.5,right-left,17,'#F6F9FB')
        label(17,yy,name,7.55)
        for j,value in enumerate(row):
            assert math.isfinite(value)
            top=value==min(row)
            label(xs[j],yy,f'{value:.{digits}f}'+u,7.9,top,cols[j]if top else ink,'center')
        line(left,yy+8.6,right,'#D7E3E9',.48)
    label(13,down(394),f'各行最优值加粗。弯道高差使用四版都有效的 {size} 个 0.75 米网格。P90 为第 90 百分位。',7.05,False,muted)
    label(13,down(407),'配准用整段轨迹的每秒位置估计坐标变换。角差随窗口内的取点变化，未配准行展示原始坐标下的结果。',7.05,False,muted)
    label(13,down(420),'公开方案 10 来自 wjq0825 的 PR #10。组合实验增加本组的墙面与路面位姿校正。未使用外部真值或实机测量。',7.05,False,muted)
    root=P('charts')/dest;root.mkdir(parents=True)
    for ext in ('png','pdf','svg'):fig.savefig(root/('LibraryF.'+ext),dpi=360,facecolor='white')
    fig.savefig(root/'preview.png',dpi=180,facecolor='white')
    plt.close(fig)
    print('rendered',dest)
if __name__=='__main__':plot(*sys.argv[1:])
