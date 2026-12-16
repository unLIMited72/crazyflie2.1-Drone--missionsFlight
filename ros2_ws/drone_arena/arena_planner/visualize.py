"""Matplotlib output independent of Qt; reference diagrams never certify flight."""
import numpy as np
from .model import basis
from .geometry import envelope

def draw(d,path=None,three=False,figure=None,show_roof=False):
    from matplotlib.figure import Figure
    from matplotlib.patches import Circle, Rectangle
    fig=figure or Figure(figsize=(7,10));fig.clear();ax=fig.add_subplot(111,projection='3d' if three else None)
    r=envelope(d)
    def line(p,**kw):
        p=np.asarray(p); ax.plot(p[:,0],p[:,1],p[:,2],**kw) if three else ax.plot(p[:,0],p[:,1],**kw)
    if d.get('road_network'):
        from .road_network import surfaces,world,triangles
        from matplotlib.patches import PathPatch
        from matplotlib.path import Path as MPath
        from mpl_toolkits.mplot3d.art3d import Poly3DCollection
        n=d['road_network']
        for outer,holes,color in surfaces(n):
            if three:
                tris=[np.c_[world(n,t),np.zeros(3)] for t in triangles(outer,holes)]
                ax.add_collection3d(Poly3DCollection(tris,facecolor=color,edgecolor='none'))
            else:
                from .road_network import area
                vertices=[];codes=[]
                for i,r in enumerate([outer,*holes]):
                    pts=world(n,r)
                    if (area(pts)>0)!=(i==0):pts=pts[::-1]
                    vertices.extend([*pts,pts[0]]);codes.extend([MPath.MOVETO]+[MPath.LINETO]*(len(pts)-1)+[MPath.CLOSEPOLY])
                ax.add_patch(PathPatch(MPath(vertices,codes),facecolor=color,edgecolor='none',zorder=-5))
        for v in n.get('curb_markings',[]):
            pts=world(n,v['polyline_xy_m'])
            if v.get('closed'):pts=np.vstack([pts,pts[0]])
            line(np.c_[pts,np.full(len(pts),.002)],color=v['color'],linewidth=.8)
    for o in sorted(d['objects'],key=lambda o:o['kind']!='road'):
        p=np.array(o['position']);k=o['kind'];color={'marker':'#d28b00','start':'green','rover':'purple'}.get(k,'#465363')
        color={'building':'#779ebd','house':'#bb876f','tree':'#548a58','curb':'#c7a574'}.get(o.get('appearance'),color)
        if k=='structure':
            if o.get('layer')=='roof' and not show_roof:continue
            from .facility import boxes,corners
            from matplotlib.patches import Polygon
            from mpl_toolkits.mplot3d.art3d import Poly3DCollection
            for b in boxes(o):
                pts=corners(b);alpha=.08 if b.get('material') in ('net','net_uncertainty') else .85
                if three:
                    faces=[[pts[i] for i in inds] for inds in ([0,1,2,3],[4,5,6,7],[0,1,5,4],[1,2,6,5],[2,3,7,6],[3,0,4,7])]
                    ax.add_collection3d(Poly3DCollection(faces,facecolor=b['display_color'],edgecolor='#71828b',linewidth=.4,alpha=alpha))
                else:ax.add_patch(Polygon(pts[:4,:2],facecolor=b['display_color'],edgecolor='#71828b',linewidth=.5,alpha=alpha))
            if o.get('layer')=='city' and o['id'].startswith('city_B'):
                if three:ax.text(*p,o['id'][5:],fontsize=6)
                else:ax.text(*p[:2],o['id'][5:],fontsize=6)
            continue
        if k=='road':
            sx,sy,_=o['size'];x,y=p[:2]-np.array([sx,sy])/2
            if three:
                from mpl_toolkits.mplot3d.art3d import Poly3DCollection
                ax.add_collection3d(Poly3DCollection([[(x,y,0),(x+sx,y,0),(x+sx,y+sy,0),(x,y+sy,0)]],facecolor='#434b55',alpha=.8))
            else:ax.add_patch(Rectangle((x,y),sx,sy,facecolor='#434b55',edgecolor='#e8cf70',linewidth=1,zorder=-2))
            delta=np.array([sx/2,0,0]) if sx>sy else np.array([0,sy/2,0])
            line([p-delta,p+delta],color='#e8cf70',linestyle='--',linewidth=.8)
            continue
        if three:ax.scatter(*p,color=color);ax.text(*p,o['id'],fontsize=7)
        else:
            ax.plot(*p[:2],'o',color=color,markersize=4);ax.text(*p[:2],o['id'],fontsize=7)
        if k in ('ring','gate'):
            b=basis(o)
            if k=='ring':
                for radius in [o['inner_diameter']/2,o['outer_diameter']/2]:
                    theta=np.linspace(0,2*np.pi,65);line(p+np.cos(theta)[:,None]*b[1]*radius+np.sin(theta)[:,None]*b[2]*radius,color=color)
            else:
                uv=np.array([[-1,-1],[-1,1],[1,1],[1,-1],[-1,-1]])
                line(p+uv[:,0,None]*b[1]*o['width']/2+uv[:,1,None]*b[2]*o['height']/2,color=color)
            line([p,p+b[0]*.5],color='red')
        if k=='wall':
            e=np.r_[o['end'],p[2]];line([p,e],color=color,linewidth=4)
            if three:line([p,p+[0,0,o['height']],e+[0,0,o['height']],e],color=color)
        if k=='pillar':
            theta=np.linspace(0,2*np.pi,40)
            for z in ([0,o['height']] if three else [0]):line(p+np.c_[np.cos(theta)*o['radius'],np.sin(theta)*o['radius'],np.full(40,z)],color=color)
            if not three:ax.add_patch(Circle(p[:2],o['radius']+r,fill=False,linestyle='--',edgecolor='orange',alpha=.5))
        if k=='no_fly':
            size=np.array(o['size']);lo=p-size/2;hi=p+size/2
            from .facility import corners
            from matplotlib.patches import Polygon
            from mpl_toolkits.mplot3d.art3d import Poly3DCollection
            pts=corners(o)
            if three:ax.add_collection3d(Poly3DCollection([[pts[i] for i in ids] for ids in ([0,1,2,3],[4,5,6,7],[0,1,5,4],[1,2,6,5],[2,3,7,6],[3,0,4,7])],facecolor=color,alpha=.7))
            else:ax.add_patch(Polygon(pts[:4,:2],facecolor=color,edgecolor='#35475a',alpha=.85))
        if k=='rover':line([(*q,p[2]) for q in o['route']],color='purple',linestyle='--')
    if path:
        line([p['position'] for p in path['points']],color='#0078d4',linewidth=2)
    lo,hi=np.array(d['bounds']);ax.set_xlim(lo[0],hi[0]);ax.set_ylim(lo[1],hi[1]);ax.set_xlabel('X [m]');ax.set_ylabel('Y [m]')
    if three:ax.set_zlim(lo[2],hi[2]);ax.set_zlabel('Z [m]');ax.set_box_aspect(hi-lo)
    else:ax.set_aspect('equal')
    ax.grid(True,alpha=.3);ax.set_title('OFFLINE REFERENCE — NOT FLIGHT AUTHORIZATION')
    fig.tight_layout();return fig

def save_plot(d,path,filename,three=False):
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    fig=draw(d,path,three);FigureCanvasAgg(fig);fig.savefig(filename,dpi=140)
