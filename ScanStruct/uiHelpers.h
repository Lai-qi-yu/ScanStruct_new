#ifndef UIHELPERS_H
#define UIHELPERS_H

#include <QProgressDialog>

namespace UiHelpers {

inline void fixProgressDialogPalette(QProgressDialog &dlg)
{
    dlg.setStyleSheet(
        "QProgressDialog { background-color: white; }"
        "QProgressDialog QLabel { color: black; }"
        "QProgressDialog QPushButton { color: black; background-color: #f0f0f0;"
        "  border: 1px solid #c0c0c0; border-radius: 3px; padding: 4px 16px; }"
        "QProgressBar { border: 1px solid #c0c0c0; border-radius: 4px;"
        "  text-align: center; background-color: white; color: black; }"
        "QProgressBar::chunk { background-color: #037dda; }"
    );
}

}

#endif // UIHELPERS_H
