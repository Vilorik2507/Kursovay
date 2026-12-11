#include "Scene.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iterator>
#include <initializer_list>
#include <sstream>
#include <string>

namespace
{
    constexpr int W = 1500, H = 790;
    constexpr double PI = 3.14159265358979323846;
    constexpr double SCALE = 80.0;
    constexpr double PX = 500.0, PY = 115.0;
    constexpr double ROD_RADIUS = 6.0, TIP_RADIUS = 69.0;
    constexpr double ZL = 450.0, ZR = 550.0, ZT = 650.0, ZB = 695.0;
    constexpr double STEPS[] = {1.0/5, 1.0/10, 1.0/30, 1.0/60, 1.0/120, 1.0/240};
    constexpr int SL = 1150, SR = 1340, FIRST = 22, ROW = 51;
    constexpr int SLIDER_COUNT = 11;
    constexpr double CONTACT_DT = 1.0/600.0;
    constexpr double BOB_RADIUS = TIP_RADIUS / SCALE;
    constexpr double FLOOR_Y = 695.0, MONSTER_RADIUS = 22.0;
    constexpr double MONSTER_SPEED = 420.0;
    constexpr double MONSTER_STAGE_X = 840.0, MONSTER_GOAL_X = 42.0;
    constexpr double HOP_SPEED = 120.0, CROSSING_MARGIN = 10.0;
    constexpr double PLAN_RETRY = 0.04;
    constexpr double MAX_LENGTH = 6.5;
    struct Obstacle { double r,e,mu; COLORREF color; };
    const Obstacle obstacles[] = {
        {0.38,0.90,0.10,RGB(246,180,205)},
        {0.38,0.55,0.35,RGB(221,116,157)},
        {0.38,0.25,0.65,RGB(179,77,121)}
    };
    const COLORREF BG = RGB(246,163,193), INK = RGB(49,32,39);
    const COLORREF WALL = RGB(255,215,230), CREAM = RGB(255,229,238);
    const COLORREF PINK = RGB(226,76,130), DARK = RGB(176,63,105);
    const COLORREF MUTED = RGB(151,96,116), WHITE = RGB(255,250,251);

    struct Vec { double x, y; };
    Vec Tip(const PendulumPhysics& p)
    {
        return {PX + SCALE*p.getBobX(), PY + SCALE*p.getBobY()};
    }
    Vec Pivot(const PendulumPhysics& p)
    {
        return {PX+SCALE*(p.getBobX()-p.getCurrentLength()*std::sin(p.getAngle())),
                PY+SCALE*(p.getBobY()-p.getCurrentLength()*std::cos(p.getAngle()))};
    }
    double Sq(double x) { return x*x; }
    double PointRectDist2(Vec p)
    {
        return Sq(p.x - std::clamp(p.x, ZL, ZR)) +
               Sq(p.y - std::clamp(p.y, ZT, ZB));
    }
    double PointSegmentDist2(Vec p, Vec a, Vec b)
    {
        double dx = b.x-a.x, dy = b.y-a.y;
        double len2 = dx*dx+dy*dy;
        if (len2 == 0) return Sq(p.x-a.x)+Sq(p.y-a.y);
        double t = std::clamp(((p.x-a.x)*dx+(p.y-a.y)*dy)/len2, 0.0, 1.0);
        return Sq(p.x-a.x-t*dx)+Sq(p.y-a.y-t*dy);
    }
    bool SegmentHitsRect(Vec a, Vec b)
    {
        double lo = 0, hi = 1;
        auto clip = [&](double p, double d, double mn, double mx)
        {
            if (std::abs(d) < 1e-10) return p >= mn && p <= mx;
            double t1=(mn-p)/d, t2=(mx-p)/d;
            if (t1 > t2) std::swap(t1,t2);
            lo=std::max(lo,t1); hi=std::min(hi,t2);
            return lo <= hi;
        };
        return clip(a.x,b.x-a.x,ZL,ZR) && clip(a.y,b.y-a.y,ZT,ZB);
    }
    double SegmentRectDist2(Vec a, Vec b)
    {
        if (SegmentHitsRect(a,b)) return 0;
        double d=std::min(PointRectDist2(a),PointRectDist2(b));
        for (Vec c : {Vec{ZL,ZT},Vec{ZR,ZT},Vec{ZL,ZB},Vec{ZR,ZB}})
            d=std::min(d,PointSegmentDist2(c,a,b));
        return d;
    }
    int I(double x) { return static_cast<int>(std::lround(x)); }
    void Fill(HDC dc,int x,int y,int w,int h,COLORREF color)
    {
        RECT r{x,y,x+w,y+h}; HBRUSH b=CreateSolidBrush(color);
        FillRect(dc,&r,b); DeleteObject(b);
    }
    void Line(HDC dc, int x1,int y1,int x2,int y2,COLORREF color,int thickness=1)
    {
        HPEN pen=CreatePen(PS_SOLID,thickness,color);
        HGDIOBJ old=SelectObject(dc,pen);
        MoveToEx(dc,x1,y1,nullptr); LineTo(dc,x2,y2);
        SelectObject(dc,old); DeleteObject(pen);
    }
    void Circle(HDC dc,int x,int y,int r,COLORREF color)
    {
        HBRUSH b=CreateSolidBrush(color);
        HGDIOBJ ob=SelectObject(dc,b), op=SelectObject(dc,GetStockObject(NULL_PEN));
        Ellipse(dc,x-r,y-r,x+r,y+r);
        SelectObject(dc,op); SelectObject(dc,ob); DeleteObject(b);
    }
    void Poly(HDC dc, const POINT* points, int count, COLORREF color)
    {
        HBRUSH b=CreateSolidBrush(color);
        HGDIOBJ ob=SelectObject(dc,b), op=SelectObject(dc,GetStockObject(NULL_PEN));
        Polygon(dc,points,count);
        SelectObject(dc,op); SelectObject(dc,ob); DeleteObject(b);
    }
    void Capsule(HDC dc,Vec a,Vec b,int r,COLORREF color)
    {
        Line(dc,I(a.x),I(a.y),I(b.x),I(b.y),color,2*r);
        Circle(dc,I(a.x),I(a.y),r,color);
        Circle(dc,I(b.x),I(b.y),r,color);
    }
    void OutlineRect(HDC dc,int x,int y,int w,int h,COLORREF fill,COLORREF edge,int thick=1)
    {
        HBRUSH br=CreateSolidBrush(fill); HPEN pen=CreatePen(PS_SOLID,thick,edge);
        HGDIOBJ ob=SelectObject(dc,br), op=SelectObject(dc,pen);
        Rectangle(dc,x,y,x+w,y+h);
        SelectObject(dc,op); SelectObject(dc,ob); DeleteObject(pen); DeleteObject(br);
    }
    void Oval(HDC dc,int x,int y,int rx,int ry,COLORREF fill,COLORREF edge,int thick=2)
    {
        HBRUSH br=CreateSolidBrush(fill); HPEN pen=CreatePen(PS_SOLID,thick,edge);
        HGDIOBJ ob=SelectObject(dc,br), op=SelectObject(dc,pen);
        Ellipse(dc,x-rx,y-ry,x+rx+1,y+ry+1);
        SelectObject(dc,op); SelectObject(dc,ob); DeleteObject(pen); DeleteObject(br);
    }
    void Shape(HDC dc,int x,int y,POINT start,std::initializer_list<POINT> curves,
               COLORREF fill,COLORREF edge,int thick=2)
    {
        HBRUSH br=CreateSolidBrush(fill); HPEN pen=CreatePen(PS_SOLID,thick,edge);
        HGDIOBJ ob=SelectObject(dc,br), op=SelectObject(dc,pen);
        BeginPath(dc); MoveToEx(dc,x+start.x,y+start.y,nullptr);
        POINT pts[3]; int k=0;
        for (auto v:curves) {
            pts[k++]={x+v.x,y+v.y};
            if(k==3) { PolyBezierTo(dc,pts,3); k=0; }
        }
        CloseFigure(dc); EndPath(dc); StrokeAndFillPath(dc);
        SelectObject(dc,op); SelectObject(dc,ob); DeleteObject(pen); DeleteObject(br);
    }
    void Text(HDC dc,int x,int y,const std::wstring& s,COLORREF color,int size=19,bool bold=true)
    {
        HFONT f=CreateFontW(-size,0,0,0,bold?FW_BOLD:FW_NORMAL,FALSE,FALSE,FALSE,
            DEFAULT_CHARSET,OUT_DEFAULT_PRECIS,CLIP_DEFAULT_PRECIS,ANTIALIASED_QUALITY,
            DEFAULT_PITCH|FF_DONTCARE,L"Comic Sans MS");
        HGDIOBJ old=SelectObject(dc,f);
        SetBkMode(dc,TRANSPARENT); SetTextColor(dc,color);
        TextOutW(dc,x,y,s.c_str(),static_cast<int>(s.size()));
        SelectObject(dc,old); DeleteObject(f);
    }
    void StopSign(HDC dc,int x,int y,int r)
    {
        const COLORREF sign=RGB(230,136,167), rim=RGB(255,225,236);
        Fill(dc,x-4,y+r-2,8,34,sign);
        POINT pts[8];
        for(int i=0;i<8;++i) {
            double a=PI/8+i*PI/4;
            pts[i]={x+I(r*std::cos(a)),y+I(r*std::sin(a))};
        }
        Poly(dc,pts,8,sign);
        for(int i=0;i<8;++i) {
            double a=PI/8+i*PI/4;
            pts[i]={x+I((r-5)*std::cos(a)),y+I((r-5)*std::sin(a))};
        }
        Poly(dc,pts,8,rim);
        for(int i=0;i<8;++i) {
            double a=PI/8+i*PI/4;
            pts[i]={x+I((r-9)*std::cos(a)),y+I((r-9)*std::sin(a))};
        }
        Poly(dc,pts,8,sign);
        Text(dc,x-26,y-15,L"STOP",WHITE,21);
    }
    void Character(HDC dc,int x,int y)
    {
        const COLORREF brown=RGB(182,111,46), dark=RGB(92,54,30);
        const COLORREF face=RGB(255,223,174), belly=RGB(246,193,118);
        const COLORREF black=RGB(32,23,20);
        Shape(dc,x,y,{-12,38},{{-33,49},{-62,33},{-63,12},{-69,-12},{-40,-22},{-30,-6},
            {-14,-16},{-31,13},{-18,18},{-8,20},{-4,26},{-12,38}},brown,dark,3);
        Oval(dc,x+8,y+22,25,29,brown,dark,3);
        Oval(dc,x+13,y+20,15,21,belly,dark,1);
        Oval(dc,x+31,y+40,15,8,belly,dark,3);
        Oval(dc,x-5,y+48,13,8,belly,dark,3);
        Oval(dc,x-23,y-31,13,8,brown,dark,3);
        Oval(dc,x+32,y-37,10,14,brown,dark,3);
        Oval(dc,x+5,y-21,34,39,face,dark,3);
        Capsule(dc,{double(x-13),double(y-40)},{double(x-4),double(y-43)},3,black);
        Capsule(dc,{double(x-4),double(y-43)},{double(x+2),double(y-42)},3,black);
        Capsule(dc,{double(x+11),double(y-43)},{double(x+20),double(y-40)},3,black);
        Oval(dc,x-6,y-30,7,4,WHITE,black,2);
        Oval(dc,x+16,y-31,7,4,WHITE,black,2);
        Circle(dc,x-5,y-30,3,black); Circle(dc,x+15,y-31,3,black);
        Line(dc,x+6,y-30,x+3,y-20,black,2);
        Line(dc,x+3,y-20,x+6,y-17,black,2);
        Line(dc,x-3,y-14,x,y-11,black,2);
        Line(dc,x,y-11,x+11,y-12,black,2);
        Line(dc,x+11,y-12,x+13,y-15,black,2);
        Shape(dc,x,y,{-7,-5},{{-1,-9},{11,-8},{19,-9},{14,1},{5,4},{-7,-5}},WHITE,black,2);
        Line(dc,x-9,y-12,x-13,y-2,black,2);
        Line(dc,x+19,y-13,x+23,y-3,black,2);
        Line(dc,x-1,y+5,x+6,y+9,black,2);
        Line(dc,x+6,y+9,x+13,y+4,black,2);
        Oval(dc,x-21,y+12,9,10,face,dark,2);
        Oval(dc,x-13,y+25,8,9,face,dark,2);
    }
    void DrawPendulum(HDC dc,Vec a,Vec b,const PendulumPhysics& p,double area)
    {
        int thickness=std::clamp(I(3.0+4.0*std::sqrt(area/100.0)),3,12);
        if(p.getCurrentLength() < p.getLength()-0.002) {
            // Approximate slack-rope illustration, not a second physics model.
            const double sag=std::min(95.0, SCALE*std::sqrt(std::max(0.0,
                p.getLength()*p.getLength()-p.getCurrentLength()*p.getCurrentLength()))*0.35);
            Vec previous=a;
            for(int i=1;i<=24;++i) {
                double t=i/24.0;
                Vec next{a.x+(b.x-a.x)*t,a.y+(b.y-a.y)*t+4*t*(1-t)*sag};
                Capsule(dc,previous,next,thickness/2+2,INK);
                previous=next;
            }
            previous=a;
            for(int i=1;i<=24;++i) {
                double t=i/24.0;
                Vec next{a.x+(b.x-a.x)*t,a.y+(b.y-a.y)*t+4*t*(1-t)*sag};
                Capsule(dc,previous,next,std::max(1,thickness/2),RGB(140,126,133));
                previous=next;
            }
        } else {
            Capsule(dc,a,b,thickness/2+2,INK);
            Capsule(dc,a,b,std::max(1,thickness/2),RGB(140,126,133));
        }
        Character(dc,I(b.x),I(b.y));
        Oval(dc,I(a.x),I(a.y),13,13,PINK,INK,3);
        Circle(dc,I(a.x),I(a.y),5,RGB(145,91,110));
    }
    void TrashBin(HDC dc,int x,int y)
    {
        const COLORREF metal=RGB(195,207,215), dark=RGB(108,122,134);
        POINT body[]={{x-48,y-70},{x+48,y-70},{x+34,y+32},{x-34,y+32}};
        HBRUSH br=CreateSolidBrush(metal); HPEN pen=CreatePen(PS_SOLID,3,INK);
        HGDIOBJ ob=SelectObject(dc,br), op=SelectObject(dc,pen);
        Polygon(dc,body,4);
        SelectObject(dc,op); SelectObject(dc,ob); DeleteObject(br); DeleteObject(pen);
        Line(dc,x-24,y-49,x-17,y+22,dark,2);
        Line(dc,x,y-49,x,y+22,dark,2);
        Line(dc,x+24,y-49,x+17,y+22,dark,2);
        Oval(dc,x,y-70,52,15,metal,INK,3);
        // Closed lid: the orange character starts standing on it.
        Oval(dc,x,y-70,43,9,RGB(218,227,233),INK,2);
    }
    void Monster(HDC dc,int x,int y,bool hit)
    {
        const COLORREF orange=RGB(255,169,61), edge=RGB(171,93,26);
        // A small round orange creature with ears, short limbs and big eyes.
        Shape(dc,x,y,{-12,-15},{{-22,-27},{-25,-17},{-17,-10},
            {-9,-9},{-9,-14},{-12,-15}},orange,edge,2);
        Shape(dc,x,y,{12,-15},{{21,-27},{26,-17},{17,-10},
            {9,-9},{9,-14},{12,-15}},orange,edge,2);
        Oval(dc,x-18,y+4,6,9,orange,edge,2);
        Oval(dc,x+18,y+4,6,9,orange,edge,2);
        Oval(dc,x-10,y+17,8,5,orange,edge,2);
        Oval(dc,x+10,y+17,8,5,orange,edge,2);
        Oval(dc,x,y,19,20,hit?RGB(255,211,119):orange,edge,2);
        Oval(dc,x-7,y-4,6,8,WHITE,WHITE,1);
        Oval(dc,x+7,y-4,6,8,WHITE,WHITE,1);
        Circle(dc,x-8,y-3,3,INK); Circle(dc,x+6,y-3,3,INK);
        Line(dc,x-10,y-14,x-5,y-15,INK,2);
        Line(dc,x+5,y-15,x+10,y-14,INK,2);
        Line(dc,x-7,y+7,x,y+9,edge,2);
        Line(dc,x,y+9,x+7,y+7,edge,2);
    }
    std::wstring Num(double x,int precision=2)
    {
        std::wostringstream s; s<<std::fixed<<std::setprecision(precision)<<x; return s.str();
    }
    void Button(HDC dc,int x,int y,int w,const std::wstring& label,bool active=false)
    {
        OutlineRect(dc,x,y,w,49,active?DARK:PINK,INK,2);
        Text(dc,x+(w-static_cast<int>(label.size())*11)/2,y+12,label,WHITE,21);
    }
    double Fraction(double value,double low,double high)
    { return std::clamp((value-low)/(high-low),0.0,1.0); }
    void Slider(HDC dc,int row,const std::wstring& name,const std::wstring& value,double t)
    {
        int y=FIRST+ROW*row;
        Text(dc,SL,y,name,INK,18);
        Line(dc,SL,y+32,SR,y+32,INK,9);
        Line(dc,SL,y+32,SR,y+32,RGB(244,178,202),5);
        int x=SL+I((SR-SL)*t);
        if(x>SL) Line(dc,SL,y+32,x,y+32,PINK,5);
        Oval(dc,x,y+32,10,10,PINK,INK,2);
        Text(dc,1353,y+22,value,INK,15);
    }
    bool ToCanvas(int px,int py,int width,int height,int& x,int& y)
    {
        if(width<=0 || height<=0) return false;
        double scale=std::min(double(width)/W,double(height)/H);
        int dw=std::max(1,I(W*scale)),dh=std::max(1,I(H*scale));
        x=I((px-(width-dw)/2)*double(W)/dw);
        y=I((py-(height-dh)/2)*double(H)/dh);
        return x>=0 && x<W && y>=0 && y<H;
    }
}

Scene::Scene(PendulumPhysics& model,double startAngle)
    : physics(model), initialAngle(startAngle)
{
    physics.setInitialAngle(initialAngle);
    Reset();
}

bool Scene::IsPassSafe() const
{
    Vec a=Pivot(physics), b=Tip(physics);
    return SegmentRectDist2(a,b)>Sq(ROD_RADIUS) && PointRectDist2(b)>Sq(TIP_RADIUS);
}

void Scene::Reset()
{
    analysis.Reset();
    physics.setRopeMaterial(youngMPa*1e6,areaMM2*1e-6);
    physics.setRopeDamping(radialDamping);
    physics.setWind(windAmplitude,windFrequency);
    physics.reset();
    UpdatePivot(0.0);
    lastCollision=-1; collisionUntil=0.0;
    monsterX=1052.0; monsterY=461.0;
    monsterVx=0.0; monsterVy=0.0;
    monsterHopStarted=false;
    monsterOnFloor=false; monsterWaiting=false; monsterDirection=-1;
    monsterHitUntil=0.0;
    monsterCrossing=false; nextPlanTime=0.0;
    accumulator=0; simulationTime=0; safeSince=0; lastSafeDuration=0; stepCount=0;
    safe=IsPassSafe();
    analysis.RecordSafeState(0.0, safe);
    initialEnergy=physics.getEnergy();
    maxEnergyDeviation=0.0;
    lastAngularAcceleration=0.0;
}

void Scene::UpdatePivot(double t)
{
    SetPivotFor(physics,t);
}

void Scene::SetPivotFor(PendulumPhysics& model,double t) const
{
    // Prescribed horizontal motion; the physical model receives x, v and a.
    const double w=2*PI*0.45;
    const double q=w*t;
    model.setPivotState(pivotAmplitude*std::sin(q),0.0,
        pivotAmplitude*w*std::cos(q),0.0,-pivotAmplitude*w*w*std::sin(q),0.0);
}

void Scene::CheckContacts(double t)
{
    ResolveSceneContacts(physics,t,true);
}

void Scene::ResolveSceneContacts(PendulumPhysics& model,double t,bool record)
{
    // Geometry belongs to the scene. The impulse and friction belong to PendulumPhysics.
    for(int pass=0;pass<4;++pass) {
        bool overlap=false;
        for(int i=0;i<3;++i) {
            if(!obstacleEnabled[i]) continue;
            const auto& o=obstacles[i];
            double dx=model.getBobX()-obstacleX[i], dy=model.getBobY()-obstacleY[i];
            double d=std::hypot(dx,dy), penetration=BOB_RADIUS+o.r-d;
            if(penetration<=1e-6) continue;
            overlap=true;
            double nx=d>1e-9?dx/d:0.0, ny=d>1e-9?dy/d:-1.0;
            bool hit=model.resolveCollision(nx,ny,0,0,o.e,o.mu);
            model.correctCollisionPosition(nx,ny,penetration+1e-5);
            if(hit && record) { lastCollision=i; collisionUntil=t+0.20; }
        }
        // Keep the bob above the floor when using a long or elastic rope.
        const double floorPen=model.getBobY()+BOB_RADIUS-(FLOOR_Y-PY)/SCALE;
        if(floorPen>1e-6) {
            overlap=true;
            model.resolveCollision(0,-1,0,0,0.25,0.35);
            model.correctCollisionPosition(0,-1,floorPen+1e-5);
        }
        if(!overlap) break;
    }
}

// The prediction uses a copy of the real physics state. It never advances or
// modifies the live pendulum. Obstacles and floor are resolved exactly as in Tick.
bool Scene::CanCross(double dt,double t)
{
    PendulumPhysics future=physics;
    const double goal=monsterDirection<0 ? MONSTER_GOAL_X : MONSTER_STAGE_X;
    const double duration=std::abs(goal-monsterX)/MONSTER_SPEED;
    const int count=static_cast<int>(std::ceil((duration+0.12)/dt));
    const double y=FLOOR_Y-MONSTER_RADIUS;
    for(int i=0;i<=count;++i) {
        const double distance=std::min(std::abs(goal-monsterX),MONSTER_SPEED*i*dt);
        double x=monsterX+monsterDirection*distance;
        Vec m{x,y}, b=Tip(future), a=Pivot(future);
        if(Sq(b.x-x)+Sq(b.y-y)<Sq(TIP_RADIUS+MONSTER_RADIUS+CROSSING_MARGIN) ||
            PointSegmentDist2(m,a,b)<Sq(ROD_RADIUS+MONSTER_RADIUS+CROSSING_MARGIN)) return false;
        if(i==count) break;
        SetPivotFor(future,t+i*dt);
        future.update(dt);
        SetPivotFor(future,t+(i+1)*dt);
        ResolveSceneContacts(future,t+(i+1)*dt,false);
    }
    return true;
}

// The initial jump is also checked against the real moving pendulum.
bool Scene::CanHop(double dt,double t)
{
    PendulumPhysics future=physics;
    double x=monsterX, y=monsterY, vy=-105.0;
    const double gravity=future.getGravity()*SCALE;
    if(gravity<=0.0) return false;
    const double ground=FLOOR_Y-MONSTER_RADIUS;
    const double duration=(105.0+std::sqrt(105.0*105.0+2*gravity*(ground-y)))/gravity;
    const int count=static_cast<int>(std::ceil((duration+0.20)/dt));
    for(int i=0;i<count;++i) {
        if(y<ground) {
            x-=HOP_SPEED*dt;
            y=std::min(ground,y+vy*dt+0.5*gravity*dt*dt);
            vy+=gravity*dt;
        }
        Vec m{x,y}, b=Tip(future), a=Pivot(future);
        if(Sq(b.x-x)+Sq(b.y-y)<Sq(TIP_RADIUS+MONSTER_RADIUS+CROSSING_MARGIN) ||
            PointSegmentDist2(m,a,b)<Sq(ROD_RADIUS+MONSTER_RADIUS+CROSSING_MARGIN)) return false;
        SetPivotFor(future,t+i*dt);
        future.update(dt);
        SetPivotFor(future,t+(i+1)*dt);
        ResolveSceneContacts(future,t+(i+1)*dt,false);
    }
    return true;
}

void Scene::UpdateMonster(double dt,double t)
{
    // Hop from the lid, clear the platform edge, then walk on the floor.
    if(!monsterOnFloor) {
        if(!monsterHopStarted) {
            if(t+1e-9<nextPlanTime) return;
            nextPlanTime=t+PLAN_RETRY;
            if(!CanHop(dt,t)) { monsterWaiting=true; return; }
            monsterHopStarted=true; monsterWaiting=false;
            monsterVx=-HOP_SPEED; monsterVy=-105.0;
        }
        const double gravity=physics.getGravity()*SCALE;
        monsterX+=monsterVx*dt;
        monsterY+=monsterVy*dt+0.5*gravity*dt*dt;
        monsterVy+=gravity*dt;
        if(monsterY>=FLOOR_Y-MONSTER_RADIUS) {
            monsterY=FLOOR_Y-MONSTER_RADIUS;
            monsterVy=0; monsterOnFloor=true; nextPlanTime=t;
        }
        return;
    }
    monsterY=FLOOR_Y-MONSTER_RADIUS;
    if(t<monsterHitUntil) { monsterVx=0; return; }
    const double goal=monsterDirection<0 ? MONSTER_GOAL_X : MONSTER_STAGE_X;
    if(!monsterCrossing) {
        monsterWaiting=true; monsterVx=0;
        if(t+1e-9<nextPlanTime) return;
        nextPlanTime=t+PLAN_RETRY;
        if(!CanCross(dt,t)) return;
        monsterCrossing=true;
        monsterWaiting=false;
    }
    // Predict the complete route in either direction before starting.
    monsterVx=monsterDirection*MONSTER_SPEED;
    const double distance=std::min(std::abs(goal-monsterX),MONSTER_SPEED*dt);
    monsterX+=monsterDirection*distance;
    if(std::abs(monsterX-goal)<1e-6) {
        monsterX=goal;
        monsterDirection=-monsterDirection;
        monsterVx=0;
        monsterCrossing=false;
        nextPlanTime=t+dt;
    }
}

void Scene::CheckMonsterContact(double t)
{
    // The monster is a prescribed moving collider, not a second dynamic pendulum.
    // Use the physical module's own impulse and position correction.
    const double dx=physics.getBobX()-(monsterX-PX)/SCALE;
    const double dy=physics.getBobY()-(monsterY-PY)/SCALE;
    const double d=std::hypot(dx,dy);
    const double pen=BOB_RADIUS+MONSTER_RADIUS/SCALE-d;
    if(pen<=1e-6) return;
    const double nx=d>1e-9?dx/d:0.0, ny=d>1e-9?dy/d:-1.0;
    const bool hit=physics.resolveCollision(nx,ny,monsterVx/SCALE,monsterVy/SCALE,0.45,0.30);
    physics.correctCollisionPosition(nx,ny,pen+1e-5);
    if(hit) { monsterHitUntil=t+0.35; monsterWaiting=false; monsterCrossing=false; nextPlanTime=t+0.35; }
}

void Scene::Tick()
{
    const double previousVelocity=physics.getAngularVelocity();
    // Short contact intervals avoid skipping obstacles at a large outer step.
    const int n=std::max(1,static_cast<int>(std::ceil(timeStep/CONTACT_DT-1e-10)));
    const double dt=timeStep/n;
    for(int i=0;i<n;++i) {
        const double t=simulationTime+i*dt;
        UpdatePivot(t);
        physics.update(dt);
        UpdatePivot(t+dt);
        CheckContacts(t+dt);
        UpdateMonster(dt,t+dt);
        CheckMonsterContact(t+dt);
        // Measure safe intervals at the contact substep, not at render FPS.
        const bool nowSafe=IsPassSafe();
        if(nowSafe && !safe) safeSince=t+dt;
        if(!nowSafe && safe) lastSafeDuration=t+dt-safeSince;
        safe=nowSafe;
        analysis.RecordSafeState(t + dt, nowSafe);
    }
    lastAngularAcceleration=(physics.getAngularVelocity()-previousVelocity)/timeStep;
    simulationTime += timeStep;
    ++stepCount;
    analysis.RecordSample(
        physics,
        simulationTime,
        timeStep
    );
    if (std::abs(initialEnergy) > 1e-9)
        maxEnergyDeviation=std::max(maxEnergyDeviation,
            std::abs(physics.getEnergy()-initialEnergy)/std::abs(initialEnergy)*100.0);

}

void Scene::Advance(double frameTime)
{
    if (paused || activeSlider>=0 || draggedObstacle>=0) return;
    accumulator += std::clamp(frameTime,0.0,0.1);
    while(accumulator >= timeStep) {
        Tick(); accumulator -= timeStep;
    }
}

void Scene::SetSlider(int row,int x)
{
    const double t=Fraction(x,SL,SR);
    switch(row) {
    case 0: physics.setMass(0.5+0.5*std::round(t*9)); break;
    case 1: physics.setLength(2.0+0.1*std::round(t*((MAX_LENGTH-2.0)*10))); break;
    case 2: initialAngle=(-80+5*std::round(t*32))*PI/180; physics.setInitialAngle(initialAngle); break;
    case 3: physics.setDamping(0.25*std::round(t*20)); break;
    case 4: stepIndex=I(t*(std::size(STEPS)-1)); timeStep=STEPS[stepIndex]; break;
    case 5: youngMPa=3.0*std::pow(2000.0/3.0,t); break;
    case 6: areaMM2=80.0+5.0*std::round(t*24); break;
    case 7: radialDamping=0.25*std::round(t*40); break;
    case 8: windAmplitude=0.25*std::round(t*40); break;
    case 9: windFrequency=0.05+0.05*std::round(t*39); break;
    case 10: pivotAmplitude=0.05*std::round(t*20); break;
    default: return;
    }
    Reset();
}

void Scene::MouseDown(int px,int py,int width,int height)
{
    int x,y; if(!ToCanvas(px,py,width,height,x,y)) return;
    // Hit testing uses exactly the circles used by the collision solver.
    for(int i=2;i>=0;--i) {
        if(!obstacleEnabled[i]) continue;
        const double ox=PX+SCALE*obstacleX[i], oy=PY+SCALE*obstacleY[i];
        if(Sq(x-ox)+Sq(y-oy)<=Sq(obstacles[i].r*SCALE+5)) {
            draggedObstacle=i; dragOffsetX=x-ox; dragOffsetY=y-oy;
            accumulator=0; return;
        }
    }
    if(x>=1150 && x<1480 && y>=641 && y<690) {
        if(x<1255) { paused=true; accumulator=0; Tick(); }
        else if(x<1367) { paused=!paused; accumulator=0; }
        else { Reset(); paused=true; }
        return;
    }
    if(y>=596 && y<630 && x>=1150 && x<1480) {
        int i=std::min(2,(x-1150)/110);
        obstacleEnabled[i]=!obstacleEnabled[i];
        Reset(); return;
    }
    for(int row=0;row<SLIDER_COUNT;++row) {
        int top=FIRST+row*ROW;
        if(x>=SL-12 && x<=SR+12 && y>=top+19 && y<=top+45) {
            activeSlider=row; SetSlider(row,x); return;
        }
    }
}

void Scene::MouseMove(int px,int py,int width,int height)
{
    if(width<=0 || height<=0) return;
    int x=0,y=0; ToCanvas(px,py,width,height,x,y);
    if(draggedObstacle>=0) {
        const int i=draggedObstacle;
        const double r=obstacles[i].r*SCALE;
        obstacleX[i]=(std::clamp(x-dragOffsetX,15.0+r,1115.0-r)-PX)/SCALE;
        obstacleY[i]=(std::clamp(y-dragOffsetY,135.0+r,FLOOR_Y-r)-PY)/SCALE;
        return;
    }
    if(activeSlider>=0) SetSlider(activeSlider,x);
}

void Scene::MouseUp() {
    if(draggedObstacle>=0) { monsterCrossing=false; nextPlanTime=simulationTime; }
    activeSlider=-1; draggedObstacle=-1;
}

void Scene::Draw(HDC target,int width,int height) const
{
    if (width<=0 || height<=0) return;
    HDC dc=CreateCompatibleDC(target);
    if (!dc) return;
    HBITMAP buffer=CreateCompatibleBitmap(target,W,H);
    if (!buffer) { DeleteDC(dc); return; }
    HGDIOBJ oldBitmap=SelectObject(dc,buffer);
    if (!oldBitmap || oldBitmap==HGDI_ERROR) { DeleteObject(buffer); DeleteDC(dc); return; }
    if (showAnalysis)
    {
        analysis.Draw(dc, W, H);
    }
    else{
        Fill(dc,0,0,W,H,BG);
        OutlineRect(dc,10,10,1110,718,WALL,INK,3);
        OutlineRect(dc,1130,10,360,718,CREAM,INK,3);
        int saved=SaveDC(dc);
        IntersectClipRect(dc,13,13,1117,725);
        StopSign(dc,90,248,40); StopSign(dc,585,225,47); StopSign(dc,795,340,43);
        StopSign(dc,225,175,29); StopSign(dc,340,300,32); StopSign(dc,690,130,29);
        StopSign(dc,125,470,34); StopSign(dc,570,510,35); StopSign(dc,865,205,27);
        StopSign(dc,1010,295,33); StopSign(dc,990,120,28);
        OutlineRect(dc,13,695,1104,30,PINK,INK,2);
        OutlineRect(dc,1005,600,112,125,PINK,INK,3);
        Fill(dc,1015,622,35,13,DARK); Fill(dc,1062,650,40,12,DARK);
        TrashBin(dc,1052,568);
        // A plain floor mark identifies the passage; no red/green zone or dashed frame.
        Fill(dc,I(ZL),I(FLOOR_Y),I(ZR-ZL),5,MUTED);
        Monster(dc,I(monsterX),I(monsterY),simulationTime<monsterHitUntil);
        // Draw exactly the same geometry that is passed to the contact detector.
        for(int i=0;i<3;++i) {
            const auto& o=obstacles[i];
            if(!obstacleEnabled[i]) continue;
            int x=I(PX+obstacleX[i]*SCALE), y=I(PY+obstacleY[i]*SCALE), r=I(o.r*SCALE);
            bool flash=lastCollision==i && simulationTime<collisionUntil;
            Oval(dc,x,y,r,r,flash?WHITE:o.color,INK,draggedObstacle==i?5:3);
            Text(dc,x-6,y-14,std::to_wstring(i+1),INK,21);
            Text(dc,x-50,y+r+5,L"e="+Num(o.e)+L"  μ="+Num(o.mu),INK,13);
        }
        Vec pivot=Pivot(physics);
        OutlineRect(dc,I(PX-90),47,180,15,PINK,INK,2);
        Line(dc,I(PX-92),74,I(PX+92),74,MUTED,3);
        OutlineRect(dc,I(pivot.x)-21,65,42,I(pivot.y)-65,PINK,INK,3);
        DrawPendulum(dc,pivot,Tip(physics),physics,areaMM2);
        // Live measurements make subtle extension and wind visible without adding footer cards.
        Text(dc,26,22,L"Длина: "+Num(physics.getCurrentLength(),3)+L" м",INK,17);
        Text(dc,26,45,L"Растяжение: "+Num(physics.getRopeExtension()*1000,1)+L" мм",INK,17);
        Text(dc,26,68,L"Натяжение: "+Num(physics.getRopeTension(),1)+L" Н",INK,17);
        Text(dc,26,91,(safe?L"Текущий интервал: ":L"Последний интервал: ")+Num(safe?GetCurrentSafeDuration():GetLastSafeDuration())+L" с",INK,15);
        const double wind=physics.getWindForceX();
        Text(dc,890,22,L"Ветер: "+Num(wind,2)+L" Н",INK,17);
        if(std::abs(wind)>0.03) {
            int x=990, y=62, end=x+I(std::clamp(wind/10.0,-1.0,1.0)*95);
            if(std::abs(end-x)>2) {
                Line(dc,x,y,end,y,DARK,4);
                int sign=end>x?1:-1;
                Line(dc,end,y,end-10*sign,y-7,DARK,3);
                Line(dc,end,y,end-10*sign,y+7,DARK,3);
            }
        }
         RestoreDC(dc,saved);

        Slider(dc,0,L"Масса",Num(physics.getMass(),1)+L" кг",Fraction(physics.getMass(),0.5,5.0));
        Slider(dc,1,L"Длина",Num(physics.getLength(),1)+L" м",Fraction(physics.getLength(),2.0,MAX_LENGTH));
        Slider(dc,2,L"Начальный угол",Num(initialAngle*180/PI,0)+L"°",Fraction(initialAngle*180/PI,-80,80));
        Slider(dc,3,L"Затухание",Num(physics.getDamping()),Fraction(physics.getDamping(),0,5));
        Slider(dc,4,L"Внешний шаг времени",Num(timeStep,4)+L" с",double(stepIndex)/(std::size(STEPS)-1));
        Slider(dc,5,L"Модуль Юнга",Num(youngMPa,1)+L" МПа",std::log(youngMPa/3.0)/std::log(2000.0/3.0));
        Slider(dc,6,L"Сечение верёвки",Num(areaMM2,0)+L" мм²",Fraction(areaMM2,80,200));
        Slider(dc,7,L"Радиальное затухание",Num(radialDamping,2),Fraction(radialDamping,0,10));
        Slider(dc,8,L"Сила ветра",Num(windAmplitude,1)+L" Н",Fraction(windAmplitude,0,10));
        Slider(dc,9,L"Частота ветра",Num(windFrequency,2)+L" Гц",Fraction(windFrequency,0.05,2));
        Slider(dc,10,L"Ход подвеса",Num(pivotAmplitude,2)+L" м",Fraction(pivotAmplitude,0,1));
        Text(dc,1150,574,L"Препятствия (вкл./выкл.)",INK,16);
        for(int i=0;i<3;++i) {
            int x=1150+i*110;
            OutlineRect(dc,x,600,22,22,obstacleEnabled[i]?PINK:WHITE,INK,2);
            if(obstacleEnabled[i]) { Line(dc,x+4,610,x+9,615,INK,2); Line(dc,x+9,615,x+18,605,INK,2); }
            Text(dc,x+29,600,std::to_wstring(i+1),INK,18);
        }
        Button(dc,1150,641,100,L"Шаг");
        Button(dc,1260,641,100,paused?L"Пуск":L"Пауза",!paused);
        Button(dc,1370,641,105,L"Сброс");
        Text(dc, 1150, 699, L"[G] Анализ движения", INK, 15);

        auto measurement = [&](int x,int w,const std::wstring& label) {
            OutlineRect(dc,x,738,w,40,CREAM,INK,2);
            HFONT font=CreateFontW(-18,0,0,0,FW_BOLD,FALSE,FALSE,FALSE,
                DEFAULT_CHARSET,OUT_DEFAULT_PRECIS,CLIP_DEFAULT_PRECIS,ANTIALIASED_QUALITY,
                DEFAULT_PITCH|FF_DONTCARE,L"Comic Sans MS");
            HGDIOBJ old=SelectObject(dc,font);
            SetBkMode(dc,TRANSPARENT); SetTextColor(dc,INK);
            RECT r{x+5,738,x+w-5,778};
            DrawTextW(dc,label.c_str(),-1,&r,DT_CENTER|DT_VCENTER|DT_SINGLELINE|DT_END_ELLIPSIS|DT_NOPREFIX);
            SelectObject(dc,old); DeleteObject(font);
        };
        measurement(10,235,L"Время: "+Num(simulationTime)+L" с");
        measurement(255,230,L"Угол: "+Num(physics.getAngle()*180/PI,1)+L"°");
        measurement(495,470,L"Угловая скорость: "+Num(physics.getAngularVelocity())+L" рад/с");
        measurement(975,515,L"Угловое ускорение: "+(stepCount?Num(lastAngularAcceleration)+L" рад/с²":L"—"));
    }
    double s=std::min(static_cast<double>(width)/W,static_cast<double>(height)/H);
    int dw=std::max(1,I(W*s)), dh=std::max(1,I(H*s));
    const int x = (width-dw)/2;
    const int y = (height-dh)/2;
    if (y > 0) Fill(target,0,0,width,y,BG);
    if (y+dh < height) Fill(target,0,y+dh,width,height-y-dh,BG);
    if (x > 0) Fill(target,0,y,x,dh,BG);
    if (x+dw < width) Fill(target,x+dw,y,width-x-dw,dh,BG);
    if (dw == W && dh == H) BitBlt(target,x,y,dw,dh,dc,0,0,SRCCOPY);
    else {
        SetStretchBltMode(target,HALFTONE);
        SetBrushOrgEx(target,0,0,nullptr);
        StretchBlt(target,x,y,dw,dh,dc,0,0,W,H,SRCCOPY);
    }
    SelectObject(dc,oldBitmap); DeleteObject(buffer); DeleteDC(dc);
}

void Scene::KeyDown(WPARAM key)
{
    if (key == 'G' || key == 'g')
    {
        showAnalysis = !showAnalysis;
    }
}