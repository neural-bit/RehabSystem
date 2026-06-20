#include "RehabSystem.h"
#include <QtWidgets/QApplication>

int main(int argc, char *argv[])
{
    QApplication app(argc, argv);
    RehabSystem window;
    window.show();
    return app.exec();
}
