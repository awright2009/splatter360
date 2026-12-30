#include "viewer.hpp"
#include <GL/glew.h>
#include <GL/glx.h>
#include <X11/XKBlib.h>
#include <X11/keysym.h>
#include <iostream>
#include <poll.h>
#include <set>
#include <sstream>

namespace
{
using namespace std;
using Clock = chrono::steady_clock;

struct XApp : Viewer
{
    Display *d = nullptr;
    Window win = 0, menu = 0;
    Colormap cmap = 0;
    GLXContext gl = nullptr;
    Cursor blank = 0;
    Atom closeRequest{};
    GC gc = nullptr;
    int w = 1100, h = 720;
    bool locked = false, shown = false, mapped = false;
    set<KeySym> down;
    static constexpr int row = 23;
    vector<pair<int, string>> entries;

    ~XApp()
    {
        if (!d)
            return;
        if (gl)
        {
            if (renderer.vao)
                renderer.destroy();
            glXMakeCurrent(d, None, nullptr);
            glXDestroyContext(d, gl);
        }
        if (gc)
            XFreeGC(d, gc);
        if (blank)
            XFreeCursor(d, blank);
        if (win)
            XDestroyWindow(d, win);
        if (cmap)
            XFreeColormap(d, cmap);
        XCloseDisplay(d);
    }
    void init(bool smoke)
    {
        d = XOpenDisplay(nullptr);
        if (!d)
            throw runtime_error("Cannot open DISPLAY. Use X11 or XWayland with GLX.");
        if (smoke)
        {
            w = 640;
            h = 400;
        }
        int attributes[] = {GLX_RGBA, GLX_DOUBLEBUFFER, GLX_RED_SIZE, 8,   GLX_GREEN_SIZE, 8, GLX_BLUE_SIZE,
                            8,        GLX_DEPTH_SIZE,   24,           None};
        auto vi = glXChooseVisual(d, DefaultScreen(d), attributes);
        if (!vi)
            throw runtime_error("GLX double-buffered visual unavailable");
        Window root = RootWindow(d, vi->screen);
        cmap = XCreateColormap(d, root, vi->visual, AllocNone);
        XSetWindowAttributes attr{};
        attr.colormap = cmap;
        attr.event_mask =
            StructureNotifyMask | KeyPressMask | KeyReleaseMask | ButtonPressMask | PointerMotionMask | FocusChangeMask;
        win =
            XCreateWindow(d, root, 0, 0, w, h, 0, vi->depth, InputOutput, vi->visual, CWColormap | CWEventMask, &attr);
        gl = glXCreateContext(d, vi, nullptr, True);
        XFree(vi);
        if (!gl || !glXMakeCurrent(d, win, gl))
            throw runtime_error("GLX initialization failed");
        glewExperimental = GL_TRUE;
        if (glewInit() != GLEW_OK || !GLEW_VERSION_4_4)
            throw runtime_error("OpenGL 4.4 required");
        glGetError();
        renderer.init();
        closeRequest = XInternAtom(d, "WM_DELETE_WINDOW", False);
        XSetWMProtocols(d, win, &closeRequest, 1);
        Bool supported;
        XkbSetDetectableAutoRepeat(d, True, &supported);
        char zero = 0;
        Pixmap mask = XCreateBitmapFromData(d, win, &zero, 1, 1);
        XColor color{};
        blank = XCreatePixmapCursor(d, mask, mask, &color, &color, 0, 0);
        XFreePixmap(d, mask);
        menu = XCreateSimpleWindow(d, win, 0, 0, 260, 19 * row, 1, 0x728596, 0x182333);
        XSelectInput(d, menu, ExposureMask | ButtonPressMask);
        gc = XCreateGC(d, menu, 0, nullptr);
        XSetForeground(d, gc, 0xffffff);
        XStoreName(d, win, "PlyView - right click for controls");
        XMapWindow(d, win);
    }
    void lock(bool on)
    {
        if (on == locked)
            return;
        if (on)
        {
            if (XGrabPointer(d, win, False, ButtonPressMask | PointerMotionMask, GrabModeAsync, GrabModeAsync, win,
                             blank, CurrentTime) != GrabSuccess)
                return;
            XWarpPointer(d, None, win, 0, 0, 0, 0, w / 2, h / 2);
        }
        else
            XUngrabPointer(d, CurrentTime);
        locked = on;
    }
    int cycle(bool up) const
    {
        int other = up ? cam.forward : cam.up;
        int a = up ? cam.up : cam.forward;
        do
        {
            a = (a + 1) % 6;
        } while (a / 2 == (other < 0 ? (up ? 2 : 1) : other / 2));
        return (up ? 20 : 30) + a;
    }
    void drawMenu()
    {
        auto axisName = [](int i) { return string(i < 0 ? "Camera" : array{"+X", "-X", "+Y", "-Y", "+Z", "-Z"}[i]); };
        entries = {{cycle(true), "U    Up          " + axisName(cam.up)},
                   {cycle(false), "F    Forward     " + axisName(cam.forward)},
                   {cam.left ? 40 : 41, cam.left ? "H    Left-handed" : "H    Right-handed"},
                   {10, "0    Automatic view"},
                   {11, "P    Points"},
                   {12, "M    Mesh"},
                   {13, "G    Gaussian splats"},
                   {14, sh ? "C    Directional color on" : "C    Directional color off"},
                   {15, "Home Frame scene"},
                   {55, "End  Go to centroid"},
                   {16, "PgUp Previous pose"},
                   {17, "PgDn Next pose"},
                   {50, "+    Double scale"},
                   {51, "-    Halve scale"},
                   {52, "1    Reset scale"},
                   {53, "]    Faster travel"},
                   {54, "[    Slower travel"},
                   {2, "Q    Quit"}};
        XClearWindow(d, menu);
        for (size_t i = 0; i < entries.size(); ++i)
        {
            auto &[id, label] = entries[i];
            if (id == 10 + mode)
                label += " *";
            XDrawString(d, menu, gc, 10, int(i) * row + 16, label.c_str(), int(label.size()));
        }
    }
    void popup(bool on)
    {
        lock(false);
        down.clear();
        shown = on;
        if (on)
        {
            XMapRaised(d, menu);
            drawMenu();
        }
        else
            XUnmapWindow(d, menu);
    }
    void action(int id)
    {
        if (id == 2)
            quit = true;
        else if ((id != 12 || !scene.triangles.empty()) && (id != 13 || !scene.splats.empty()))
            selectCommand(id);
        if (shown)
            drawMenu();
    }
    void key(KeySym k)
    {
        switch (k)
        {
        case XK_Escape:
            popup(false);
            break;
        case XK_q:
            quit = true;
            break;
        case XK_Tab:
            popup(!shown);
            break;
        case XK_u:
            action(cycle(true));
            break;
        case XK_f:
            action(cycle(false));
            break;
        case XK_h:
            action(cam.left ? 40 : 41);
            break;
        case XK_0:
            action(10);
            break;
        case XK_p:
            action(11);
            break;
        case XK_m:
            action(12);
            break;
        case XK_g:
            action(13);
            break;
        case XK_c:
            action(14);
            break;
        case XK_End:
            action(55);
            break;
        case XK_Home:
            action(15);
            break;
        case XK_Page_Up:
            action((down.contains(XK_Control_L) || down.contains(XK_Control_R)) ? 18 : 16);
            break;
        case XK_Page_Down:
            action((down.contains(XK_Control_L) || down.contains(XK_Control_R)) ? 19 : 17);
            break;
        case XK_equal:
        case XK_plus:
        case XK_KP_Add:
            action(50);
            break;
        case XK_minus:
        case XK_KP_Subtract:
            action(51);
            break;
        case XK_1:
            action(52);
            break;
        case XK_bracketright:
            action(53);
            break;
        case XK_bracketleft:
            action(54);
            break;
        }
    }
    void event(XEvent &e)
    {
        switch (e.type)
        {
        case ClientMessage:
            if (Atom(e.xclient.data.l[0]) == closeRequest)
                quit = true;
            break;
        case MapNotify:
            mapped = true;
            break;
        case UnmapNotify:
            mapped = false;
            break;
        case ConfigureNotify:
            w = e.xconfigure.width;
            h = e.xconfigure.height;
            break;
        case FocusOut:
            popup(false);
            break;
        case Expose:
            if (shown)
                drawMenu();
            break;
        case KeyPress: {
            auto k = XLookupKeysym(&e.xkey, 0);
            if (down.insert(k).second || k == XK_Page_Up || k == XK_Page_Down)
                key(k);
            break;
        }
        case KeyRelease:
            down.erase(XLookupKeysym(&e.xkey, 0));
            break;
        case ButtonPress:
            if (e.xbutton.button == Button3)
                popup(!shown);
            else if (e.xbutton.button == Button1)
            {
                if (e.xbutton.window == menu)
                {
                    size_t i = e.xbutton.y / row;
                    if (i < entries.size())
                        action(entries[i].first);
                }
                else if (shown)
                    popup(false);
                else
                    lock(!locked);
            }
            break;
        case MotionNotify:
            if (locked)
            {
                int dx = e.xmotion.x - w / 2, dy = e.xmotion.y - h / 2;
                if (dx || dy)
                {
                    turn(float(dx), float(dy));
                    XWarpPointer(d, None, win, 0, 0, 0, 0, w / 2, h / 2);
                }
            }
            break;
        }
    }
    void run(bool smoke)
    {
        auto last = Clock::now(), next = last, tick = last;
        int frames = 0;
        while (!quit)
        {
            while (XPending(d))
            {
                XEvent e;
                XNextEvent(d, &e);
                event(e);
            }
            if (quit)
                return;
            auto now = Clock::now();
            if (!mapped || now < next)
            {
                pollfd fd{ConnectionNumber(d), POLLIN, 0};
                poll(&fd, 1, mapped ? int(chrono::ceil<chrono::milliseconds>(next - now).count()) : -1);
                continue;
            }
            next = now + interval;
            auto held = [&](KeySym a, KeySym b) { return down.contains(a) || down.contains(b); };
            if (!shown)
                travel(held(XK_w, XK_Up) - held(XK_s, XK_Down), held(XK_d, XK_Right) - held(XK_a, XK_Left),
                       held(XK_Return, XK_KP_Enter) - held(XK_Shift_L, XK_Shift_R),
                       chrono::duration<float>(now - last).count());
            last = now;
            renderer.draw(scene, cam, w, h, mode, 2.f, sh);
            if (smoke && frames == 4)
            {
                vector<unsigned char> rgb(w * h * 3);
                glPixelStorei(GL_PACK_ALIGNMENT, 1);
                glReadPixels(0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE, rgb.data());
                if (glGetError() != GL_NO_ERROR)
                    throw runtime_error("OpenGL readback failed");
                ofstream out("preview.ppm", ios::binary);
                out << "P6\n" << w << " " << h << "\n255\n";
                for (int i = h - 1; i >= 0; --i)
                    out.write(reinterpret_cast<char *>(rgb.data() + 3 * i * w), 3 * w);
                if (!out)
                    throw runtime_error("Cannot write preview.ppm");
                cout << glGetString(GL_RENDERER) << " / " << scene.vertices.size() << " vertices\n";
                return;
            }
            glXSwapBuffers(d, win);
            ++frames;
            if (!smoke && now - tick >= chrono::milliseconds(500))
            {
                ostringstream t;
                t << "PlyView | " << file.filename().string() << " | " << scene.vertices.size() << " vertices | "
                  << cam.scale << "x | speed " << speed;
                if (cam.up < 0)
                    t << " | " << poses[indexPose].time << "s";
                t << " | " << int(frames / chrono::duration<double>(now - tick).count() + .5)
                  << " fps | Right click for controls";
                XStoreName(d, win, t.str().c_str());
                tick = now;
                frames = 0;
            }
        }
    }
};
} // namespace
int main(int argc, char **argv)
{
    bool smoke = argc > 1 && std::string(argv[1]) == "--smoke";
    if (argc != 2 + int(smoke) || std::string(argv[1]) == "--help")
    {
        std::cerr << "Usage: PlyView [--smoke] model.ply\n";
        return argc == 2 && std::string(argv[1]) == "--help" ? 0 : 2;
    }
    try
    {
        XApp app;
        app.init(smoke);
        app.loadScene(argv[1 + int(smoke)]);
        app.run(smoke);
    }
    catch (const std::exception &e)
    {
        std::cerr << "PlyView: " << e.what() << '\n';
        return 1;
    }
}
