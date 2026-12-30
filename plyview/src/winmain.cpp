#include "viewer.hpp"
#include <GL/glew.h>
#include <GL/wglew.h>
#include <chrono>
#include <commdlg.h>
#include <fstream>
#include <mmsystem.h>
#include <shellapi.h>
#include <sstream>
#include <windows.h>
using namespace std;
using Clock = chrono::steady_clock;
namespace
{
HWND win;
Viewer viewer;
bool locked = false, active = false;
HMENU menu;
void lockMouse(bool on)
{
    if (on == locked)
        return;
    locked = on;
    if (on)
    {
        SetCapture(win);
        RECT area;
        GetClientRect(win, &area);
        MapWindowPoints(win, nullptr, reinterpret_cast<POINT *>(&area), 2);
        ClipCursor(&area);
        ShowCursor(FALSE);
    }
    else
    {
        ClipCursor(nullptr);
        ShowCursor(TRUE);
        if (GetCapture() == win)
            ReleaseCapture();
    }
}
void openFile(filesystem::path path = {})
{
    lockMouse(false);
    if (path.empty())
    {
        wchar_t buf[32768] = {};
        OPENFILENAMEW of{sizeof(of)};
        of.hwndOwner = win;
        of.lpstrFile = buf;
        of.nMaxFile = 32768;
        of.lpstrFilter = L"PLY models\0*.ply\0All files\0*.*\0";
        of.Flags = OFN_FILEMUSTEXIST | OFN_NOCHANGEDIR;
        if (!GetOpenFileNameW(&of))
            return;
        path = buf;
    }
    try
    {
        viewer.loadScene(path);
    }
    catch (const exception &e)
    {
        MessageBoxA(win, e.what(), "PlyView", MB_ICONERROR);
    }
}
void command(int id)
{
    lockMouse(false);
    if (id == 1)
        openFile();
    if (id == 2)
        viewer.quit = true;
    viewer.selectCommand(id);
}
void buildMenu()
{
    menu = CreateMenu();
    auto add = [](const wchar_t *name, int start, initializer_list<const wchar_t *> items) {
        auto m = CreatePopupMenu();
        AppendMenuW(menu, MF_POPUP, UINT_PTR(m), name);
        for (auto label : items)
            AppendMenuW(m, MF_STRING, start++, label);
    };
    add(L"&File", 1, {L"&Open PLY...\tO", L"E&xit"});
    add(L"&View", 10,
        {L"Automatic", L"Points", L"Mesh", L"Gaussian splats", L"Directional color", L"Frame scene\tHome",
         L"Previous camera\tPgUp", L"Next camera\tPgDn", L"Back one minute\tCtrl+PgUp",
         L"Forward one minute\tCtrl+PgDn"});
    for (int i : {20, 30})
        add(i == 20 ? L"&Up" : L"&Forward", i, {L"+X", L"-X", L"+Y", L"-Y", L"+Z", L"-Z"});
    add(L"&Handedness", 40, {L"Right-handed", L"Left-handed"});
    add(L"&Scale", 50,
        {L"Double scale\t+", L"Halve scale\t-", L"Reset scale\t1", L"Faster travel\t]", L"Slower travel\t[", L"Go to centroid\tEnd"});
    SetMenu(win, menu);
}
void syncMenu()
{
    auto check = [](int id, bool yes) { CheckMenuItem(menu, id, MF_BYCOMMAND | (yes ? MF_CHECKED : MF_UNCHECKED)); };
    auto enable = [](int id, bool yes) { EnableMenuItem(menu, id, MF_BYCOMMAND | (yes ? MF_ENABLED : MF_GRAYED)); };
    for (int i = 0; i < 6; i++)
    {
        check(20 + i, viewer.cam.up == i);
        check(30 + i, viewer.cam.forward == i);
        enable(30 + i, i / 2 != (viewer.cam.up < 0 ? 1 : viewer.cam.up / 2));
    }
    for (int i = 0; i < 4; i++)
        check(10 + i, i == viewer.mode);
    check(14, viewer.sh);
    check(40, !viewer.cam.left);
    check(41, viewer.cam.left);
    enable(12, !viewer.scene.triangles.empty());
    enable(13, !viewer.scene.splats.empty());
    enable(14, !viewer.scene.splats.empty());
    enable(16, !viewer.poses.empty());
    enable(17, !viewer.poses.empty());
    enable(18, !viewer.poses.empty());
    enable(19, !viewer.poses.empty());
}
LRESULT CALLBACK proc(HWND h, UINT msg, WPARAM w, LPARAM l)
{
    switch (msg)
    {
    case WM_CLOSE:
        viewer.quit = true;
        return 0;
    case WM_SETFOCUS:
        active = true;
        break;
    case WM_KILLFOCUS:
        active = false;
        lockMouse(false);
        break;
    case WM_CAPTURECHANGED:
    case WM_ENTERMENULOOP:
        lockMouse(false);
        break;
    case WM_INITMENU:
        syncMenu();
        break;
    case WM_LBUTTONDOWN:
        lockMouse(!locked);
        return 0;
    case WM_INPUT:
        if (locked)
        {
            RAWINPUT r{};
            UINT size = sizeof r;
            if (GetRawInputData((HRAWINPUT)l, RID_INPUT, &r, &size, sizeof(RAWINPUTHEADER)) == size &&
                r.header.dwType == RIM_TYPEMOUSE && !(r.data.mouse.usFlags & MOUSE_MOVE_ABSOLUTE))
            {
                viewer.turn(float(r.data.mouse.lLastX), float(r.data.mouse.lLastY));
            }
        }
        break;
    case WM_COMMAND:
        command(LOWORD(w));
        return 0;
    case WM_DROPFILES: {
        auto d = (HDROP)w;
        wchar_t buf[32768]{};
        DragQueryFileW(d, 0, buf, 32768);
        DragFinish(d);
        openFile(buf);
        return 0;
    }
    case WM_KEYDOWN:
        if ((l & (1 << 30)) && w != VK_PRIOR && w != VK_NEXT)
            return 0;
        switch (w)
        {
        case VK_ESCAPE:
            lockMouse(false);
            break;
        case 'O':
            command(1);
            break;
        case VK_END:
            command(55);
            break;
        case VK_HOME:
            command(15);
            break;
        case VK_PRIOR:
            command((GetKeyState(VK_CONTROL) & 0x8000) ? 18 : 16);
            break;
        case VK_NEXT:
            command((GetKeyState(VK_CONTROL) & 0x8000) ? 19 : 17);
            break;
        case VK_ADD:
        case VK_OEM_PLUS:
            command(50);
            break;
        case VK_SUBTRACT:
        case VK_OEM_MINUS:
            command(51);
            break;
        case '1':
            command(52);
            break;
        case VK_OEM_6:
            command(53);
            break;
        case VK_OEM_4:
            command(54);
            break;
        }
        return 0;
    }
    return DefWindowProcW(h, msg, w, l);
}
void moveCamera(float dt)
{
    auto key = [](int k) { return (GetAsyncKeyState(k) & 0x8000) != 0; };
    viewer.travel((key('W') || key(VK_UP)) - (key('S') || key(VK_DOWN)),
                  (key('D') || key(VK_RIGHT)) - (key('A') || key(VK_LEFT)), key(VK_RETURN) - key(VK_SHIFT), dt);
}
void snapshot(int w, int h)
{
    int stride = (3 * w + 3) & ~3;
    vector<unsigned char> b(stride * h);
    glReadPixels(0, 0, w, h, GL_BGR, GL_UNSIGNED_BYTE, b.data());
    BITMAPFILEHEADER f{0x4D42, DWORD(54 + b.size()), 0, 0, 54};
    BITMAPINFOHEADER i{40, w, h, 1, 24, BI_RGB};
    ofstream out("preview.bmp", ios::binary);
    out.write((char *)&f, sizeof f).write((char *)&i, sizeof i).write((char *)b.data(), b.size());
    if (!out || glGetError())
        throw runtime_error("Framebuffer readback failed");
}
void run(HDC dc, bool smoke)
{
    auto last = Clock::now(), next = last, tick = last;
    int frames = 0;
    while (!viewer.quit)
    {
        MSG m;
        while (PeekMessageW(&m, nullptr, 0, 0, PM_REMOVE))
        {
            TranslateMessage(&m);
            DispatchMessageW(&m);
        }
        if (viewer.quit)
            break;
        if (IsIconic(win))
        {
            WaitMessage();
            continue;
        }
        auto now = Clock::now();
        if (now < next)
        {
            MsgWaitForMultipleObjectsEx(0, nullptr, DWORD(chrono::ceil<chrono::milliseconds>(next - now).count()),
                                        QS_ALLINPUT, MWMO_INPUTAVAILABLE);
            continue;
        }
        if (smoke && frames && now - last < Viewer::interval)
            throw runtime_error("Frame cap");
        next = now + Viewer::interval;
        if (active)
            moveCamera(min(.05f, chrono::duration<float>(now - last).count()));
        last = now;
        RECT r;
        GetClientRect(win, &r);
        int w = max(1L, r.right), h = max(1L, r.bottom);
        viewer.renderer.draw(viewer.scene, viewer.cam, w, h, viewer.mode, 2.f, viewer.sh);
        ++frames;
        if (smoke && frames == 5)
        {
            snapshot(w, h);
            break;
        }
        SwapBuffers(dc);
        if (!smoke && now - tick >= chrono::milliseconds(500))
        {
            wostringstream title;
            title << L"PlyView   |   "
                  << (viewer.file.empty() ? L"Open a PLY with O or drag it here" : viewer.file.filename().wstring())
                  << L"   |   " << viewer.scene.vertices.size() << L" vertices   |   " << viewer.cam.scale
                  << L"x   |   speed " << viewer.speed;
            if (viewer.cam.up < 0)
                title << L"   |   reference " << viewer.poses[viewer.indexPose].time << L"s";
            title << L"   |   " << int(frames / chrono::duration<double>(now - tick).count() + .5) << L" fps";
            SetWindowTextW(win, title.str().c_str());
            frames = 0;
            tick = now;
        }
    }
}
} // namespace
int WINAPI WinMain(HINSTANCE inst, HINSTANCE, LPSTR, int show)
{
    int argc = 0;
    auto args = CommandLineToArgvW(GetCommandLineW(), &argc);
    bool smoke = argc > 1 && wstring(args[1]) == L"--smoke";
    filesystem::path path = argc > 1 + int(smoke) ? args[1 + int(smoke)] : L"";
    LocalFree(args);
    HDC dc = nullptr;
    HGLRC rc = nullptr;
    int code = 0;
    try
    {
        SetProcessDPIAware();
        WNDCLASSW wc{};
        wc.style = CS_OWNDC;
        wc.lpfnWndProc = proc;
        wc.hInstance = inst;
        wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
        wc.lpszClassName = L"PlyView";
        RegisterClassW(&wc);
        win = CreateWindowW(wc.lpszClassName, L"PlyView", WS_OVERLAPPEDWINDOW, CW_USEDEFAULT, CW_USEDEFAULT,
                            smoke ? 960 : 1280, smoke ? 600 : 800, nullptr, nullptr, inst, nullptr);
        if (!win)
            throw runtime_error("Window creation failed");
        buildMenu();
        DragAcceptFiles(win, TRUE);
        RAWINPUTDEVICE mouse{1, 2, 0, win};
        if (!RegisterRawInputDevices(&mouse, 1, sizeof mouse))
            throw runtime_error("Mouse registration failed");
        dc = GetDC(win);
        PIXELFORMATDESCRIPTOR pd{};
        pd.nSize = sizeof pd;
        pd.nVersion = 1;
        pd.dwFlags = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
        pd.iPixelType = PFD_TYPE_RGBA;
        pd.cColorBits = 32;
        pd.cDepthBits = 24;
        if (!SetPixelFormat(dc, ChoosePixelFormat(dc, &pd), &pd))
            throw runtime_error("Pixel format unavailable");
        rc = wglCreateContext(dc);
        glewExperimental = GL_TRUE;
        if (!rc || !wglMakeCurrent(dc, rc) || glewInit() != GLEW_OK || !wglCreateContextAttribsARB)
            throw runtime_error("WGL initialization failed");
        int attrs[] = {
            WGL_CONTEXT_MAJOR_VERSION_ARB,    4, WGL_CONTEXT_MINOR_VERSION_ARB, 4, WGL_CONTEXT_PROFILE_MASK_ARB,
            WGL_CONTEXT_CORE_PROFILE_BIT_ARB, 0};
        auto core = wglCreateContextAttribsARB(dc, nullptr, attrs);
        wglMakeCurrent(nullptr, nullptr);
        wglDeleteContext(rc);
        rc = core;
        if (!rc || !wglMakeCurrent(dc, rc) || glewInit() != GLEW_OK)
            throw runtime_error("Requires OpenGL 4.4");
        glGetError();
        if (wglSwapIntervalEXT)
            wglSwapIntervalEXT(0);
        viewer.renderer.init();
        if (smoke)
            viewer.loadScene(path);
        else
        {
            ShowWindow(win, show);
            if (!path.empty())
                openFile(path);
        }
        struct TickResolution
        {
            bool ok = timeBeginPeriod(1) == TIMERR_NOERROR;
            ~TickResolution()
            {
                if (ok)
                    timeEndPeriod(1);
            }
        } resolution;
        run(dc, smoke);
    }
    catch (const exception &e)
    {
        code = 1;
        if (smoke)
            ofstream("smoke-error.txt") << e.what();
        else
            MessageBoxA(win, e.what(), "PlyView", MB_ICONERROR);
    }
    lockMouse(false);
    if (viewer.renderer.vao)
        viewer.renderer.destroy();
    wglMakeCurrent(nullptr, nullptr);
    if (rc)
        wglDeleteContext(rc);
    if (dc)
        ReleaseDC(win, dc);
    if (win)
        DestroyWindow(win);
    return code;
}
