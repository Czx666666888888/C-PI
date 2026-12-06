"""Draw a source-grounded preliminary-round map. No robot control output.

Source: user attachment, 第二部分 / 智能搬运赛项, 图3-1、图3-3、
表3-2、3.3任务编码、4.1.3现场初赛. Dimensions mm.
Display origin is start zone 2 outer corner, now at image bottom left.
Map rotated clockwise 90 degrees; X right, Y up. Display = (source X, 2400-source Y).
Geometry is retained in the original bottom-left source frame.
Stops are proposed, UNVERIFIED.
The 75–85 dimension in Fig3-1 is interpreted as disk intrusion into field;
nominal disk center X=2400+150-80=2470. This interpretation needs site checking.
"""
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont
import json

ROOT = Path(__file__).resolve().parents[1]
OUT = Path(__file__).resolve().parents[4] / 'docs' / 'figures' / 'logistics-map'
OUT.mkdir(parents=True, exist_ok=True)
W,H=2800,1960
im=Image.new('RGB',(W,H),'#f5f7fb'); d=ImageDraw.Draw(im)
FONT='C:/Windows/Fonts/msyh.ttc'; BOLD='C:/Windows/Fonts/msyhbd.ttc'
def text(p,s,size=27,fill='#182b43',bold=False,anchor=None):
    d.text(p,s,font=ImageFont.truetype(BOLD if bold else FONT,size),fill=fill,anchor=anchor,spacing=10)
def box(rect,fill,outline=None,width=2,r=0):
    (d.rounded_rectangle if r else d.rectangle)(rect,fill=fill,outline=outline,width=width,**({'radius':r} if r else {}))
L,T,S=170,320,.5
def xy(x,y): return (L+x*S,T+y*S)
def display_coord(x,y): return x,2400-y
def region(x0,y0,x1,y1,fill,outline=None):
    a=xy(x0,y0); b=xy(x1,y1); box((*a,*b),fill,outline)
def line(points,color,width=7,dashed=False,arrow=True):
    import math
    ps=[xy(*p) for p in points]
    if dashed:
        for a,b in zip(ps,ps[1:]):
            length=math.dist(a,b)
            for i in range(0,int(length),24):
                t=i/length; u=min((i+13)/length,1)
                d.line((a[0]+(b[0]-a[0])*t,a[1]+(b[1]-a[1])*t,a[0]+(b[0]-a[0])*u,a[1]+(b[1]-a[1])*u),fill=color,width=width)
    else: d.line(ps,fill=color,width=width,joint='curve')
    if arrow:
        a,b=ps[-2:]; ang=math.atan2(b[1]-a[1],b[0]-a[0]); length=20
        d.polygon([b,(b[0]-length*math.cos(ang-.5),b[1]-length*math.sin(ang-.5)),(b[0]-length*math.cos(ang+.5),b[1]-length*math.sin(ang+.5))],fill=color)
def stop(x,y,label,offset=(12,-35),color='#153a5b'):
    p=xy(x,y); r=10
    d.ellipse((p[0]-r,p[1]-r,p[0]+r,p[1]+r),fill='white',outline=color,width=4)
    text((p[0]+offset[0],p[1]+offset[1]),label,25,color,True)
def badge(x,y,label,color):
    p=xy(x,y); d.ellipse((p[0]-21,p[1]-21,p[0]+21,p[1]+21),fill=color)
    text(p,label,25,'white',True,'mm')

text((100,55),'智能搬运初赛｜XY 点位与作业流程',53,bold=True)
text((100,132),'依据附件图 3-1、图 3-3、表 3-2 与现场初赛流程；本图不是决赛场地图',29)
text((100,185),'单位 mm   ·   O：启停区2外角（现左下）   ·   +X 向右 / +Y 向上   ·   停靠点为建议，UNVERIFIED',28,'#a45816')

# Nominal schematic layout: preserve symmetric 450 squares and central 400 cross.
region(0,0,2400,2400,'#dde3e8','#63758b')
for x in (550,1400):
    for y in (550,1400): region(x,y,x+450,y+450,'#fff8d5','#e1d8ab')
region(0,0,910,150,'#ffffff')
region(1490,0,2400,150,'#ffffff')
region(910,0,1490,150,'#f7faff','#71809a')
region(0,910,150,1490,'#f7faff','#71809a')
region(2100,2100,2400,2400,'#3466d9')
region(0,2100,300,2400,'#3466d9')
for v in range(0,2401,200):
    p=xy(v,0); d.line((p[0],T,p[0],T+1200),fill='#c9d1dc',width=1)
    p=xy(0,v); d.line((L,p[1],L+1200,p[1]),fill='#c9d1dc',width=1)
for v in range(0,2401,400):
    p=xy(v,0); text((p[0],T+1230),str(v),24,anchor='mm')
    p=xy(0,v); text((L-25,p[1]),str(2400-v),24,anchor='rm')
text((L+1200,T+1280),'+X / mm',30,bold=True,anchor='rm')
text((L-80,T-85),'+Y / mm',30,bold=True)
# Highlight the user-selected corner and draw axes through the new origin.
op=xy(0,2400)
d.line((op[0],op[1],op[0],T-25),fill='#183b65',width=4)
d.polygon([(op[0],T-40),(op[0]-9,T-18),(op[0]+9,T-18)],fill='#183b65')
d.line((op[0],op[1],L+1272,op[1]),fill='#183b65',width=4)
d.polygon([(L+1285,op[1]),(L+1263,op[1]-9),(L+1263,op[1]+9)],fill='#183b65')
d.ellipse((op[0]-10,op[1]-10,op[0]+10,op[1]+10),fill='#db354b',outline='white',width=3)
text((op[0]-45,op[1]+85),'O (0, 0)',29,'#b42338',True)
# The +Y label above the axis already identifies its direction.
text(xy(2250,2250),'启停 1',26,'white',True,'mm')
text(xy(150,2250),'启停 2',26,'white',True,'mm')
text(xy(1625,1625),'450 × 450',26,'#7b713a',anchor='mm')
text(xy(1625,775),'禁入区',26,'#7b713a',anchor='mm')
text(xy(775,1625),'禁入区',26,'#7b713a',anchor='mm')
text(xy(775,775),'450 × 450',26,'#7b713a',anchor='mm')

# Work surfaces and their physical target centers (not vehicle stops).
for y,n in [(1050,3),(1200,2),(1350,1)]:
    p=xy(75,y); d.ellipse((p[0]-21,p[1]-21,p[0]+21,p[1]+21),fill='white',outline='#725339',width=4)
    text(p,str(n),24,'#725339',True,'mm')
for x,n in [(1050,1),(1200,2),(1350,3)]:
    p=xy(x,75); d.ellipse((p[0]-21,p[1]-21,p[0]+21,p[1]+21),fill='white',outline='#725339',width=4)
    text(p,str(n),24,'#725339',True,'mm')
p=xy(2470,1200); d.ellipse((p[0]-75,p[1]-75,p[0]+75,p[1]+75),fill='#e3f3ee',outline='#20846e',width=4)
text((p[0]-255,p[1]-120),'原料盘 Ø300',28,'#167360',True)
text((p[0],p[1]),'R',32,'#167360',True,'mm')
q0=xy(1100,2400); q1=xy(1300,2400)
d.line((*q0,*q1),fill='#7955ac',width=10)
text((650,1590),'二维码板',27,'#7955ac',True)
text((850,1590),'沿下边界随机',23,'#7955ac')
text((180,750),'粗加工台 580 × 150',28,'#725339',True)
text((1030,335),'暂存台',26,'#725339',True)
text((1030,375),'580 × 150',23,'#725339')

blue,green,orange,purple,red='#2767ce','#18896a','#d48b16','#8b55bd','#ce5265'
line([(2250,2200),(1200,2200)],blue)
line([(1250,2160),(2150,2160),(2150,1200)],green)
line([(2120,1200),(350,1200)],orange)
line([(350,1150),(350,350),(1200,350)],purple)
line([(1250,350),(1250,1240),(2150,1240)],red,dashed=True)
line([(1150,350),(1150,2200),(2250,2200)],'#526379',width=4,dashed=True)
line([(1150,2200),(150,2200),(150,2250)],'#526379',width=4,dashed=True)
for args in [(1700,2200,'A',blue),(2150,1730,'B',green),(1650,1200,'C',orange),(350,720,'D',purple),(1850,1240,'E',red)]:badge(*args)
def dock_label(x,y,name,left,top,color,width=310):
    """Label the exact proposed vehicle reference point with a leader."""
    p=xy(x,y)
    nearest=(min(max(p[0],left),left+width),min(max(p[1],top),top+78))
    d.line((p,nearest),fill=color,width=3)
    box((left,top,left+width,top+78),'#ffffff',color,2,r=10)
    text((left+12,top+6),name,24,color,True)
    dx,dy=display_coord(x,y)
    text((left+12,top+41),f'({dx}, {dy}) mm',24,color)
    stop(x,y,'',color=color)

# All ten distinct vehicle stops. Labels identify vehicle points, not rings.
docks=[(2250,2250,'S1 启停 / 返回',1000,1250,blue),
       (150,2250,'S2 启停 / 返回',180,1320,blue),
       (1200,2200,'Q 扫码停靠',810,1450,blue),
       (2150,1200,'R 原料取料停靠',1000,980,green),
       (350,1350,'C1 粗加工放 / 取',410,1040,orange),
       (350,1200,'C2 粗加工放 / 取',410,925,orange),
       (350,1050,'C3 粗加工放 / 取',410,810,orange),
       (1050,350,'T1 暂存 / 码垛',330,355,purple),
       (1200,350,'T2 暂存 / 码垛',620,550,purple),
       (1350,350,'T3 暂存 / 码垛',855,440,purple)]
for args in docks: dock_label(*args)
assert len({(x,y) for x,y,*_ in docks})==10
assert display_coord(0,2400)==(0,0)
assert display_coord(150,2250)==(150,150)
for x,y,*_ in docks:
    dx,dy=display_coord(x,y)
    assert (dx,2400-dy)==(x,y)
    assert 0<=dx<=2400 and 0<=dy<=2400
text((170,1670),'2400 × 2400 mm（2.4 × 2.4 m）',35,bold=True)
text((170,1725),'中心十字通道宽 400；蓝色启停区各 300 × 300',26)
text((170,1775),'实线 A–D：首次搬运路线示意；红虚线 E：取第二批',26)
text((170,1820),'灰虚线：返回抽签启停区；随机障碍物未画，须现场避障',26)

# Right panel: concrete coordinates and complete operation sequence.
PX=1530
box((1500,270,2710,1900),'white',r=24)
text((PX,295),'建议车体参考点坐标  (X, Y)',35,bold=True)
text((PX,350),'下列停靠点均为建议值；不等同物料中心',25,'#a45816')
rows=[('S1 / S2','启停区中心','(2250,150) / (150,150)'),
      ('Q','READ_QR 扫码','(1200,200) *'),
      ('R','PICK_RAW 原料取料','(2150,1200) *'),
      ('C1 / C2 / C3','粗加工放料 / 再取料','(350,1050/1200/1350)'),
      ('T1 / T2 / T3','暂存放料 / 同色码垛','(1050/1200/1350,2050)')]
for i,(code,name,coord) in enumerate(rows):
    y=408+i*83
    text((PX,y),code,26,bold=True);text((PX+245,y),name,25)
    text((PX+245,y+34),coord,25,'#53657d')
text((PX,842),'* R、Q 随转盘 / 板位调整；读码距离由相机标定。',24,'#a45816')
text((PX,895),'完整作业链（两批，每批 3 件）',35,bold=True)
flow=[('0','START','从抽签启停区出发'),
      ('1 · A','READ_QR','扫码 → 显示四组任务码'),
      ('2 · B','PICK_RAW_1','按第一组颜色顺序取第一批'),
      ('3 · C','COARSE_1','按第二组放满 3 件 → 按序再取回'),
      ('4 · D','STORE_1','按第二组放入暂存 1/2/3 号位'),
      ('5 · E','PICK_RAW_2','返回原料区，按第三组取第二批'),
      ('6 · C','COARSE_2','按第四组放满 3 件 → 按序再取回'),
      ('7 · D','STACK_2','暂存区同色叠放到第一批上方'),
      ('8','RETURN_HOME','回到同一抽签启停区，显示统计')]
for i,(num,name,desc) in enumerate(flow):
    y=955+i*65
    text((PX,y),num,23,'#2767ce',True)
    text((PX+110,y),name,23,bold=True)
    text((PX+405,y),desc,24)
text((PX,1570),'物料中心 ≠ 车体停靠点',31,bold=True)
text((PX,1620),'粗加工环 1/2/3： (75,1050/1200/1350)',25)
text((PX,1660),'暂存环 1/2/3： (1050/1200/1350,2325)',25)
text((PX,1700),'环距 150，首末环距 300；中心位置由示意图推算。',24)
text((PX,1750),'原料盘 Y≈1100–1300；扫码板 X≈1100–1300。',24)
text((PX,1790),'取放姿态、车体参考点、夹爪偏置及台位需实测标定。',24)
text((PX,1830),'跨区前物料须装车；离开启停区后车体只能走灰道。',24,'#a45816')

im.save(OUT/'智能搬运_XY点位与流程.png')
# Compact preview for visual inspection; full output remains high resolution.
preview=im.copy();preview.thumbnail((1600,1120));preview.save(ROOT/'build-preview.png')
assert im.size==(2800,1960)
# Check center paths against the 450 squares, with nominal 300-square footprint.
paths=[[(2250,2200),(1200,2200)],[(1250,2160),(2150,2160),(2150,1200)],
       [(2120,1200),(350,1200)],[(350,1150),(350,350),(1200,350)],
       [(1250,350),(1250,1240),(2150,1240)],
       [(1150,350),(1150,2200),(2250,2200)],[(1150,2200),(150,2200),(150,2250)]]
for path in paths:
    for a,b in zip(path,path[1:]):
        for k in range(101):
            x=a[0]+(b[0]-a[0])*k/100;y=a[1]+(b[1]-a[1])*k/100
            assert 150<=x<=2250 and 150<=y<=2250
            for ox in (550,1400):
                for oy in (550,1400):
                    assert not (x+150>ox and x-150<ox+450 and y+150>oy and y-150<oy+450)
print('PASS: 2800x1960 PNG, schematic orthogonal routes clear nominal yellow zones with fixed 300x300 footprint.')
print('UNVERIFIED: physical field, orientation changes, obstacles, reach and docking offsets.')
print('PASS: origin (0,2400) -> (0,0); S2 -> (150,150); all 10 docking coordinates round-trip.')
