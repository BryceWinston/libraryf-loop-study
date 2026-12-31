"""Field stress diagnostic from verified ROS pose logs. 7.12 in wide, no smoothing.
The curves compare each test with a full-input replay of its own program.
All keyframes are displayed. No cross-program alignment is applied.
"""
from evidence import plt,output,frame,meta,ink,soft,accent,grid,palette,Line2D
from curve_check import path,evaluate
from pathlib import Path as P
import numpy as np,json,sys
def plot(inp,tags,out,candidate='M213'):
    labels=['Full','drop2','drop6','imu6','lidar6']
    names=['PR 10',candidate]
    rows=[[(path(inp,k),json.loads((inp/k/'measured.json').read_bytes()))for k in group]for group in tags]
    summary=[[]for _ in range(2)]
    for j,row in enumerate(rows):
        assert len(row)==5
        for i,(obs,details)in enumerate(row):
            assert details['bag_sha256']==rows[1-j][i][1]['bag_sha256']
            r,sec,d=evaluate(row[0][0],obs)
            summary[j].append(dict(method=names[j],case=labels[i],metrics=r,input_sha=details['bag_sha256'],
                                    map=details['global.pcd']['sha256']))
    fig=plt.figure(figsize=(7.12,5.45),dpi=135)
    meta(fig,'Field    /    Tracking under input interruption','Independent M20 recording     •     Single CPU, offline     •     5 Hz setting     •     Official masks')
    fig.text(.045,.822,'a    Full input and drop6',fontsize=8.4,color=ink,fontweight='bold')
    legend=[Line2D([0],[0],color=ink,ls=':',lw=1.3,label='Full'),Line2D([0],[0],color=soft,lw=1.05,ls='-',label='drop6'),
        Line2D([0],[0],color=ink,marker='s',ls='none',ms=3.2,markerfacecolor='white',label='First'),
        Line2D([0],[0],color=ink,marker='x',ls='none',ms=4,label='Last')]
    fig.legend(handles=legend,ncol=4,loc='center right',bbox_to_anchor=(.972,.828),fontsize=7,handletextpad=.35,columnspacing=1.1,frameon=False)
    colors=[palette[1],accent]
    tracks=[d[0][:,5:7]-d[0][0,5:7]for row in rows for d in [row[0],row[2]]]
    joined=np.concatenate(tracks)
    xx,yy=np.floor(joined.min(0)/10)*10-5
    x2,y2=np.ceil(joined.max(0)/10)*10+5
    for j in range(2):
        ax=fig.add_axes([.052+.267*j,.347,.245,.397])
        frame(ax);ax.set_title(names[j],fontsize=8.1,color=colors[j],fontweight='bold',pad=3.8)
        ax.set_xlim(xx,x2);ax.set_ylim(yy,y2);ax.set_aspect('equal')
        ax.tick_params(labelsize=6.4,pad=1.5)
        ax.grid(color=grid,lw=.45);ax.set_axisbelow(True)
        for i in [1,0]:
            q=tracks[j*2+i]
            times=rows[j][i*2][0][:,1]
            # All keyframes stay visible, but do not connect sparse sections.
            for sub in np.split(q,np.flatnonzero(np.diff(times)>3.)+1):
                ax.plot(sub[:,0],sub[:,1],color=colors[j] if i else ink,lw=1.1 if i else 1.,ls='-'if i else ':',
                        marker='.' if len(sub)==1 else None,ms=1.75)
            if i:
                ax.scatter(q[0,0],q[0,1],s=19,marker='s',facecolors='white',edgecolors=ink,lw=.7,zorder=4)
                ax.scatter(q[-1,0],q[-1,1],s=17,marker='x',color=colors[j],lw=.9,zorder=5)
        if j==0:ax.set_ylabel('Relative Y (m)',labelpad=1.1,color=soft,fontsize=6.9)
        else:ax.tick_params(labelleft=False)
        ax.set_xlabel('Relative X (m)',labelpad=1.,color=soft,fontsize=6.9)
    fig.text(.574,.753,'3D endpoint gap (m)',fontsize=8.1,fontweight='bold',color=ink)
    for x,cap in zip([.574,.818,.951],['Input',*names]):
        fig.text(x,.695,cap,ha='left' if x==.574 else 'right',color=ink,fontsize=7.4,fontweight='bold')
    for i,cap in enumerate(labels):
        h=.631-.065*i
        fig.text(.574,h,cap,color=soft,fontsize=7.4)
        for j,x in enumerate([.818,.951]):
            fig.text(x,h,'%.3f'%summary[j][i]['metrics']['endpoint'],ha='right',fontsize=7.6,color=colors[j],fontweight='bold'if j else 'normal')
    for d in (.677,.615,.35):
        fig.add_artist(Line2D([.574,.953],[d,d],lw=.65,color=grid,transform=fig.transFigure))
    fig.text(.045,.241,'b    Position difference from each full run (m)',color=ink,fontweight='bold',fontsize=8.4)
    fig.text(.955,.241,'drop6, P90 (m)',ha='right',fontsize=7.4,color=soft)
    for j,(row,label) in enumerate(zip(rows,names)):
        _,t,trace=evaluate(row[0][0],row[2][0])
        scale=(55. if j==0 else 1.)
        ax=fig.add_axes([.137,.141-j*.082,.64,.059]);frame(ax)
        ax.plot(t,trace,color=colors[j],lw=.85,ls='-' if j else '--')
        ax.set_xlim(0.,360.);ax.set_ylim(0.,scale)
        ax.set_xticks([0,60,120,180,240,300,360]);ax.set_yticks([0,50] if j==0 else [0,1])
        ax.grid(axis='x',lw=.49,color=grid);ax.tick_params(labelsize=6.2)
        if not j:ax.tick_params(labelbottom=False)
        fig.text(.044,.154-j*.082,label,fontsize=7.2,color=colors[j],fontweight='bold')
        val=summary[j][2]['metrics']['within_three_seconds']['p90']
        fig.text(.952,.154-j*.082,'%.3f'%val,ha='right',fontsize=8,color=colors[j],fontweight='bold')
    fig.text(.045,.005,'Time in seconds. Separate vertical scales. Gaps over 3 s are left open. No surveyed trajectory.',color=soft,fontsize=6.4)
    output(fig,out/'Field')
    with (out/'field-check.json').open('x',encoding='utf8')as f:json.dump(summary,f,allow_nan=False,indent=1)
if __name__=='__main__':
    out=P(sys.argv[1]);out.mkdir(parents=True,exist_ok=True)
    assert len(sys.argv) in (12,13)
    plot(P('measured'),[sys.argv[2:7],sys.argv[7:12]],out,sys.argv[12] if len(sys.argv)>12 else 'M213')
