#include "Scene.h"
#include <chrono>
#include <windowsx.h>

#pragma comment(lib, "user32.lib")
#pragma comment(lib, "gdi32.lib")

LRESULT CALLBACK WindowProc(HWND hwnd,UINT msg,WPARAM wp,LPARAM lp)
{
    if (msg==WM_NCCREATE)
    {
        auto* cs=reinterpret_cast<CREATESTRUCTW*>(lp);
        SetWindowLongPtrW(hwnd,GWLP_USERDATA,reinterpret_cast<LONG_PTR>(cs->lpCreateParams));
    }
    auto* scene=reinterpret_cast<Scene*>(GetWindowLongPtrW(hwnd,GWLP_USERDATA));
    switch(msg)
    {
    case WM_LBUTTONDOWN:
        if(scene) {
            RECT r{}; GetClientRect(hwnd,&r);
            SetFocus(hwnd); SetCapture(hwnd);
            scene->MouseDown(GET_X_LPARAM(lp),GET_Y_LPARAM(lp),r.right,r.bottom);
            InvalidateRect(hwnd,nullptr,FALSE);
        }
        return 0;
    case WM_MOUSEMOVE:
        if(scene && (wp & MK_LBUTTON)) {
            RECT r{}; GetClientRect(hwnd,&r);
            scene->MouseMove(GET_X_LPARAM(lp),GET_Y_LPARAM(lp),r.right,r.bottom);
            InvalidateRect(hwnd,nullptr,FALSE);
        }
        return 0;
    case WM_LBUTTONUP:
        if(scene) scene->MouseUp();
        if(GetCapture()==hwnd) ReleaseCapture();
        return 0;
    case WM_CAPTURECHANGED:
        if(scene) scene->MouseUp();
        return 0;
    case WM_ERASEBKGND: return 1; // Background is painted in the back buffer.
    case WM_SIZE:
        InvalidateRect(hwnd,nullptr,FALSE);
        return 0;
    case WM_PAINT:
    {
        PAINTSTRUCT ps{};
        HDC dc=BeginPaint(hwnd,&ps);
        RECT r{}; GetClientRect(hwnd,&r);
        if(scene) scene->Draw(dc,r.right,r.bottom);
        EndPaint(hwnd,&ps);
        return 0;
    }
    case WM_DESTROY: PostQuitMessage(0); return 0;
    case WM_KEYDOWN:
        if (scene)
        {
            // Игнорируем автоповтор клавиши.
            if ((lp & (1LL << 30)) == 0)
            {
                scene->KeyDown(wp);
                InvalidateRect(hwnd, nullptr, FALSE);
            }
        }
        return 0;
    }
    return DefWindowProcW(hwnd,msg,wp,lp);

}

int main()
{
    constexpr double startAngle=-55.0*3.14159265358979323846/180.0;
    PendulumPhysics physics(2.0,6.2,0.0,startAngle);
    Scene scene(physics,startAngle);
    HINSTANCE instance=GetModuleHandleW(nullptr);
    WNDCLASSW wc{};
    wc.lpfnWndProc=WindowProc;
    wc.hInstance=instance;
    wc.hCursor=LoadCursorW(nullptr,MAKEINTRESOURCEW(32512)); // standard arrow
    wc.lpszClassName=L"PendulumGraphicsV14";
    if(!RegisterClassW(&wc)) return 1;
    RECT r{0,0,1500,790};
    AdjustWindowRect(&r,WS_OVERLAPPEDWINDOW,FALSE);
    HWND hwnd=CreateWindowExW(0,wc.lpszClassName,L"Маятник - Graphics v14",
        WS_OVERLAPPEDWINDOW,CW_USEDEFAULT,CW_USEDEFAULT,r.right-r.left,r.bottom-r.top,
        nullptr,nullptr,instance,&scene);
    if(!hwnd) return 1;
    ShowWindow(hwnd,SW_SHOW);
    UpdateWindow(hwnd);

    using Clock=std::chrono::steady_clock;
    auto previous=Clock::now();
    MSG msg{};
    while(true)
    {
        while(PeekMessageW(&msg,nullptr,0,0,PM_REMOVE))
        {
            if(msg.message==WM_QUIT) return static_cast<int>(msg.wParam);
            TranslateMessage(&msg); DispatchMessageW(&msg);
        }
        auto now=Clock::now();
        double dt=std::chrono::duration<double>(now-previous).count();
        previous=now;
        scene.Advance(dt);
        if(!IsIconic(hwnd)) InvalidateRect(hwnd,nullptr,FALSE);
        Sleep(10);
    }
}
