#pragma once

class wxTopLevelWindow;

/** @brief Keeps the window drawn in its active style when it loses the focus (GTK 3 only, no-op elsewhere).

    GTK 3 restyles every widget of a window into its "backdrop" style when the window is deactivated and
    back when it is activated again, which repaints the whole window both times. With hundreds of controls,
    and especially over a remote X connection, the repaint takes long enough to watch the controls change
    one by one. The backdrop state is cleared again before GTK repaints, so focus changes cost no repaint.
*/
void DisableBackdropRestyle(wxTopLevelWindow* window);
