#include "GTKBackdrop.h"

#include <wx/toplevel.h>

#ifdef __WXGTK3__
    #include <dlfcn.h>

namespace {

// The GTK and GLib functions are looked up in the libraries that wxWidgets has already loaded, so the
// build needs no GTK development files. The constants and signatures are part of the stable GTK 3 ABI.
using GtkWidget = void;
constexpr int GTK_STATE_FLAG_BACKDROP = 1 << 6;
constexpr int G_PRIORITY_HIGH_IDLE = 100; // runs before GDK_PRIORITY_REDRAW (120), so before the repaint

struct GtkFunctions {
    int (*getStateFlags)(GtkWidget*){ nullptr };
    void (*unsetStateFlags)(GtkWidget*, int){ nullptr };
    unsigned long (*signalConnectData)(void*, const char*, void (*)(), void*, void*, int){ nullptr };
    unsigned (*idleAddFull)(int, int (*)(void*), void*, void (*)(void*)){ nullptr };
    void* (*objectRef)(void*){ nullptr };
    void (*objectUnref)(void*){ nullptr };

    GtkFunctions()
    {
        Load(getStateFlags, "gtk_widget_get_state_flags");
        Load(unsetStateFlags, "gtk_widget_unset_state_flags");
        Load(signalConnectData, "g_signal_connect_data");
        Load(idleAddFull, "g_idle_add_full");
        Load(objectRef, "g_object_ref");
        Load(objectUnref, "g_object_unref");
    }

    bool IsValid() const
    {
        return getStateFlags && unsetStateFlags && signalConnectData && idleAddFull && objectRef && objectUnref;
    }

  private:
    template<class T> static void Load(T& function, const char* name) { function = reinterpret_cast<T>(dlsym(RTLD_DEFAULT, name)); }
};

const GtkFunctions& Gtk()
{
    static const GtkFunctions functions;
    return functions;
}

int ClearBackdrop(void* widget)
{
    if (Gtk().getStateFlags(widget) & GTK_STATE_FLAG_BACKDROP)
        Gtk().unsetStateFlags(widget, GTK_STATE_FLAG_BACKDROP); // propagates to all the children
    return 0; // G_SOURCE_REMOVE
}

void OnStateFlagsChanged(GtkWidget* widget, int /*previousFlags*/, void* /*userData*/)
{
    if ((Gtk().getStateFlags(widget) & GTK_STATE_FLAG_BACKDROP) == 0)
        return;
    // Not cleared right here: GTK is still propagating the state to the children after this signal, they
    // would keep the backdrop state. The widget is referenced until the idle callback has run.
    Gtk().idleAddFull(G_PRIORITY_HIGH_IDLE, &ClearBackdrop, Gtk().objectRef(widget), Gtk().objectUnref);
}

} // namespace

void DisableBackdropRestyle(wxTopLevelWindow* window)
{
    if (!window || !window->GetHandle() || !Gtk().IsValid())
        return;
    Gtk().signalConnectData(
        window->GetHandle(), "state-flags-changed", reinterpret_cast<void (*)()>(&OnStateFlagsChanged), nullptr, nullptr, 0);
}

#else

void DisableBackdropRestyle(wxTopLevelWindow*)
{
}

#endif
