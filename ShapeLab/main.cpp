#include "MainWindow.h"
#include <QApplication>

int main(int argc, char *argv[])
{
    /* high resolution screen support*/
    QApplication a(argc, argv);
    MainWindow w;

    w.show();

    return a.exec();
}
