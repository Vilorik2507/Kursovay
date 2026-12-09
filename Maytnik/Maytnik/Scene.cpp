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
    constexpr int W = 1300, H = 720;
    constexpr double PI = 3.14159265358979323846;
    constexpr double SCALE = 78.0;
    constexpr double PX = 360.0, PY = 104.0;
    constexpr double ROD_RADIUS = 6.0, TIP_RADIUS = 69.0;
    constexpr double ZL = 310.0, ZR = 410.0, ZT = 395.0, ZB = 625.0;
    constexpr double STEPS[] = {1.0/5, 1.0/10, 1.0/30, 1.0/60, 1.0/120, 1.0/240};
    constexpr int SL = 955, SR = 1165, FIRST = 36, ROW = 82;
    const COLORREF BG = RGB(246,163,193), INK = RGB(49,32,39);
    const COLORREF WALL = RGB(255,215,230), CREAM = RGB(255,229,238);
    const COLORREF PINK = RGB(226,76,130), DARK = RGB(176,63,105);
    const COLORREF MUTED = RGB(151,96,116), WHITE = RGB(255,250,251);

    struct Vec { double x, y; };
    Vec Tip(const PendulumPhysics& p)
    {
        double l = p.getLength() * SCALE;
        return {PX + l * std::sin(p.getAngle()), PY + l * std::cos(p.getAngle())};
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
    // Slab clipping: checks whether the centre line enters the passage.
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
    // All art is drawn with GDI. No external textures or libraries are required.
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
    // Each group of three points defines a cubic Bezier segment.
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
    // Simple geometric character. The whole illustration fits in the tip collision circle.
    void Character(HDC dc,int x,int y)
    {
        const COLORREF brown=RGB(182,111,46), dark=RGB(92,54,30);
        const COLORREF face=RGB(255,223,174), belly=RGB(246,193,118);
        const COLORREF black=RGB(32,23,20);
        // Tail, body and feet.
        Shape(dc,x,y,{-12,38},{{-33,49},{-62,33},{-63,12},{-69,-12},{-40,-22},{-30,-6},
            {-14,-16},{-31,13},{-18,18},{-8,20},{-4,26},{-12,38}},brown,dark,3);
        Oval(dc,x+8,y+22,25,29,brown,dark,3);
        Oval(dc,x+13,y+20,15,21,belly,dark,1);
        Oval(dc,x+31,y+40,15,8,belly,dark,3);
        Oval(dc,x-5,y+48,13,8,belly,dark,3);
        // Ears and face.
        Oval(dc,x-23,y-31,13,8,brown,dark,3);
        Oval(dc,x+32,y-37,10,14,brown,dark,3);
        Oval(dc,x+5,y-21,34,39,face,dark,3);
        // Smaller meme features, fully contained inside the head ellipse.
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
        // Hands around the rod endpoint.
        Oval(dc,x-21,y+12,9,10,face,dark,2);
        Oval(dc,x-13,y+25,8,9,face,dark,2);
    }
    void DrawPendulum(HDC dc,Vec a,Vec b)
    {
        Capsule(dc,a,b,6,INK);
        Capsule(dc,a,b,3,RGB(140,126,133));
        Character(dc,I(b.x),I(b.y));
        Oval(dc,I(a.x),I(a.y),13,13,PINK,INK,3);
        Circle(dc,I(a.x),I(a.y),5,RGB(145,91,110));
    }
    void Toilet(HDC dc,int x,int y)
    {
        // Large toilet far to the right, purely decorative for now.
        const COLORREF ceramic=RGB(255,251,251), shade=RGB(240,219,229);
        OutlineRect(dc,x+39,y-89,69,106,ceramic,INK,3);
        OutlineRect(dc,x+33,y-95,81,18,ceramic,INK,3);
        Oval(dc,x+39,y-52,37,78,ceramic,INK,4);
        Oval(dc,x+40,y-54,28,66,shade,shade,1);
        Shape(dc,x,y,{-26,37},{{-24,59},{-34,80},{-32,88},{-13,92},{40,92},{53,88},
            {48,66},{35,48},{31,36},{12,31},{-14,31},{-26,37}},ceramic,INK,4);
        Shape(dc,x,y,{-63,0},{{-66,28},{-44,52},{0,51},{40,52},{64,26},{64,0},
            {24,-11},{-24,-11},{-63,0}},ceramic,INK,4);
        Oval(dc,x,y,66,18,ceramic,INK,4);
        Oval(dc,x,y-1,36,8,RGB(89,61,73),INK,2);
        Oval(dc,x,y+1,23,3,RGB(233,137,176),RGB(233,137,176),1);
    }
    std::wstring Num(double x,int precision=2)
    {
        std::wostringstream s; s<<std::fixed<<std::setprecision(precision)<<x; return s.str();
    }
    void Button(HDC dc,int x,int y,int w,const std::wstring& label,bool active=false)
    {
        OutlineRect(dc,x,y,w,49,active?DARK:PINK,INK,2);
        // Center the short Russian label approximately, with no decorative panels.
        Text(dc,x+(w-static_cast<int>(label.size())*14)/2,y+9,label,WHITE,26);
    }
    double Fraction(double value,double low,double high)
    { return std::clamp((value-low)/(high-low),0.0,1.0); }
    void Slider(HDC dc,int row,const std::wstring& name,const std::wstring& value,double t)
    {
        int y=FIRST+ROW*row;
        Text(dc,SL,y,name,INK,24);
        Line(dc,SL,y+44,SR,y+44,INK,9);
        Line(dc,SL,y+44,SR,y+44,RGB(244,178,202),5);
        int x=SL+I((SR-SL)*t);
        if(x>SL) Line(dc,SL,y+44,x,y+44,PINK,5);
        Oval(dc,x,y+44,10,10,PINK,INK,2);
        Text(dc,1180,y+30,value,INK,17);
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
    Vec a{PX,PY}, b=Tip(physics);
    return SegmentRectDist2(a,b)>Sq(ROD_RADIUS) && PointRectDist2(b)>Sq(TIP_RADIUS);
}

void Scene::Reset()
{
    physics.reset();
    accumulator=0; simulationTime=0; safeSince=0; lastSafeDuration=0; stepCount=0;
    safe=IsPassSafe();
    initialEnergy=physics.getEnergy();
    maxEnergyDeviation=0.0;
    lastAngularAcceleration=0.0;
}

void Scene::Tick()
{
    const double previousVelocity=physics.getAngularVelocity();
    physics.update(timeStep);
    lastAngularAcceleration=(physics.getAngularVelocity()-previousVelocity)/timeStep;
    simulationTime += timeStep;
    ++stepCount;
    if (initialEnergy > 1e-9)
        maxEnergyDeviation=std::max(maxEnergyDeviation,
            std::abs(physics.getEnergy()-initialEnergy)/initialEnergy*100.0);
    bool nowSafe=IsPassSafe();
    if(nowSafe && !safe) safeSince=simulationTime;
    if(!nowSafe && safe) lastSafeDuration=simulationTime-safeSince;
    safe=nowSafe;
}

void Scene::Advance(double frameTime)
{
    if (paused || activeSlider>=0) return;
    accumulator += std::clamp(frameTime,0.0,0.1);
    while(accumulator >= timeStep) {
        Tick(); accumulator -= timeStep;
    }
}

void Scene::SetSlider(int row,int x)
{
    const double t=Fraction(x,SL,SR);
    switch(row) {
    case 0: physics.setMass(0.5+0.5*std::round(t*19)); break;
    case 1: physics.setLength(2.0+0.1*std::round(t*22)); break;
    case 2: initialAngle=(-80+5*std::round(t*32))*PI/180; physics.setInitialAngle(initialAngle); break;
    case 3: physics.setDamping(0.25*std::round(t*20)); break;
    case 4: stepIndex=I(t*(std::size(STEPS)-1)); timeStep=STEPS[stepIndex]; break;
    default: return;
    }
    Reset();
}

void Scene::MouseDown(int px,int py,int width,int height)
{
    int x,y; if(!ToCanvas(px,py,width,height,x,y)) return;
    if(x>=950 && x<1274) {
        if(y>=464 && y<513) { paused=true; accumulator=0; Tick(); return; }
        if(y>=523 && y<572) { paused=!paused; accumulator=0; return; }
        if(y>=582 && y<631) { Reset(); paused=true; return; }
    }
    for(int row=0;row<5;++row) {
        int top=FIRST+row*ROW;
        if(x>=SL-12 && x<=SR+12 && y>=top+28 && y<=top+59) {
            activeSlider=row; SetSlider(row,x); return;
        }
    }
}

void Scene::MouseMove(int px,int py,int width,int height)
{
    if(activeSlider<0 || width<=0 || height<=0) return;
    int x=0,y=0; ToCanvas(px,py,width,height,x,y);
    SetSlider(activeSlider,x);
}

void Scene::MouseUp() { activeSlider=-1; }

void Scene::Draw(HDC target,int width,int height) const
{
    if (width<=0 || height<=0) return;
    HDC dc=CreateCompatibleDC(target);
    if (!dc) return;
    HBITMAP buffer=CreateCompatibleBitmap(target,W,H);
    if (!buffer) { DeleteDC(dc); return; }
    HGDIOBJ oldBitmap=SelectObject(dc,buffer);
    if (!oldBitmap || oldBitmap==HGDI_ERROR) { DeleteObject(buffer); DeleteDC(dc); return; }
    Fill(dc,0,0,W,H,BG);
    OutlineRect(dc,10,10,910,650,WALL,INK,3);
    OutlineRect(dc,930,10,360,650,CREAM,INK,3);
    int saved=SaveDC(dc);
    IntersectClipRect(dc,13,13,917,657);
    // Background signs are not physical obstacles.
    StopSign(dc,100,235,40);
    StopSign(dc,515,155,47);
    StopSign(dc,685,318,43);
    // A broad empty area separates the swing and the toilet.
    OutlineRect(dc,13,625,904,32,PINK,INK,2);
    OutlineRect(dc,730,565,187,92,PINK,INK,3);
    Fill(dc,745,584,37,13,DARK); Fill(dc,857,600,42,12,DARK);
    Fill(dc,797,630,35,13,DARK); Fill(dc,160,636,38,10,DARK);
    Toilet(dc,799,475);
    // Only a subtle floor label; the passage test itself is unchanged.
    Text(dc,I(ZL)+13,I(ZB)-23,L"Проход",MUTED,16);
    OutlineRect(dc,265,14,190,43,PINK,INK,3);
    OutlineRect(dc,339,57,42,40,PINK,INK,3);
    DrawPendulum(dc,{PX,PY},Tip(physics));
    RestoreDC(dc,saved);

    Slider(dc,0,L"Масса",Num(physics.getMass(),1)+L" кг",Fraction(physics.getMass(),0.5,10.0));
    Slider(dc,1,L"Длина",Num(physics.getLength(),1)+L" м",Fraction(physics.getLength(),2.0,4.2));
    Slider(dc,2,L"Начальный угол",Num(initialAngle*180/PI,0)+L"°",Fraction(initialAngle*180/PI,-80,80));
    Slider(dc,3,L"Затухание",Num(physics.getDamping()),Fraction(physics.getDamping(),0,5));
    Slider(dc,4,L"Шаг времени",Num(timeStep,4)+L" с",double(stepIndex)/(std::size(STEPS)-1));
    Button(dc,950,464,324,L"Шаг");
    Button(dc,950,523,324,paused?L"Пуск":L"Пауза",!paused);
    Button(dc,950,582,324,L"Сброс");

    // Only the four requested live measurements are visible.
    auto measurement = [&](int x,int w,const std::wstring& label) {
        OutlineRect(dc,x,670,w,40,CREAM,INK,2);
        HFONT font=CreateFontW(-18,0,0,0,FW_BOLD,FALSE,FALSE,FALSE,
            DEFAULT_CHARSET,OUT_DEFAULT_PRECIS,CLIP_DEFAULT_PRECIS,ANTIALIASED_QUALITY,
            DEFAULT_PITCH|FF_DONTCARE,L"Comic Sans MS");
        HGDIOBJ old=SelectObject(dc,font);
        SetBkMode(dc,TRANSPARENT); SetTextColor(dc,INK);
        RECT r{x+5,670,x+w-5,710};
        DrawTextW(dc,label.c_str(),-1,&r,DT_CENTER|DT_VCENTER|DT_SINGLELINE|DT_END_ELLIPSIS|DT_NOPREFIX);
        SelectObject(dc,old); DeleteObject(font);
    };
    measurement(10,205,L"Время: "+Num(simulationTime)+L" с");
    measurement(225,200,L"Угол: "+Num(physics.getAngle()*180/PI,1)+L"°");
    measurement(435,400,L"Угловая скорость: "+Num(physics.getAngularVelocity())+L" рад/с");
    measurement(845,445,L"Угловое ускорение: "+(stepCount?Num(lastAngularAcceleration)+L" рад/с²":L"—"));

    // Keep the original aspect ratio, even on a resized window.
    double s=std::min(static_cast<double>(width)/W,static_cast<double>(height)/H);
    int dw=std::max(1,I(W*s)), dh=std::max(1,I(H*s));
    const int x = (width-dw)/2;
    const int y = (height-dh)/2;

    // Paint only the letterbox margins, never erase the scene itself.
    if (y > 0) Fill(target,0,0,width,y,BG);
    if (y+dh < height) Fill(target,0,y+dh,width,height-y-dh,BG);
    if (x > 0) Fill(target,0,y,x,dh,BG);
    if (x+dw < width) Fill(target,x+dw,y,width-x-dw,dh,BG);

    if (dw == W && dh == H)
    {
        BitBlt(target,x,y,dw,dh,dc,0,0,SRCCOPY);
    }
    else
    {
        SetStretchBltMode(target,HALFTONE);
        SetBrushOrgEx(target,0,0,nullptr);
        StretchBlt(target,x,y,dw,dh,dc,0,0,W,H,SRCCOPY);
    }
    SelectObject(dc,oldBitmap); DeleteObject(buffer); DeleteDC(dc);
}
