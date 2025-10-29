/****************************************************************************
** Meta object code from reading C++ file 'MainWindow.h'
**
** Created by: The Qt Meta Object Compiler version 67 (Qt 5.12.12)
**
** WARNING! All changes made in this file will be lost!
*****************************************************************************/

#include "../MainWindow.h"
#include <QtCore/qbytearray.h>
#include <QtCore/qmetatype.h>
#if !defined(Q_MOC_OUTPUT_REVISION)
#error "The header file 'MainWindow.h' doesn't include <QObject>."
#elif Q_MOC_OUTPUT_REVISION != 67
#error "This file was generated using the moc from 5.12.12. It"
#error "cannot be used with the include files from this version of Qt."
#error "(The moc has changed too much.)"
#endif

QT_BEGIN_MOC_NAMESPACE
QT_WARNING_PUSH
QT_WARNING_DISABLE_DEPRECATED
struct qt_meta_stringdata_MainWindow_t {
    QByteArrayData data[76];
    char stringdata0[1733];
};
#define QT_MOC_LITERAL(idx, ofs, len) \
    Q_STATIC_BYTE_ARRAY_DATA_HEADER_INITIALIZER_WITH_OFFSET(len, \
    qptrdiff(offsetof(qt_meta_stringdata_MainWindow_t, stringdata0) + ofs \
        - idx * sizeof(QByteArrayData)) \
    )
static const qt_meta_stringdata_MainWindow_t qt_meta_stringdata_MainWindow = {
    {
QT_MOC_LITERAL(0, 0, 10), // "MainWindow"
QT_MOC_LITERAL(1, 11, 18), // "doTimerGcodeMoving"
QT_MOC_LITERAL(2, 30, 0), // ""
QT_MOC_LITERAL(3, 31, 4), // "open"
QT_MOC_LITERAL(4, 36, 4), // "save"
QT_MOC_LITERAL(5, 41, 13), // "saveSelection"
QT_MOC_LITERAL(6, 55, 13), // "readSelection"
QT_MOC_LITERAL(7, 69, 16), // "signalNavigation"
QT_MOC_LITERAL(8, 86, 4), // "flag"
QT_MOC_LITERAL(9, 91, 13), // "shiftToOrigin"
QT_MOC_LITERAL(10, 105, 10), // "updateTree"
QT_MOC_LITERAL(11, 116, 14), // "mouseMoveEvent"
QT_MOC_LITERAL(12, 131, 12), // "QMouseEvent*"
QT_MOC_LITERAL(13, 144, 5), // "event"
QT_MOC_LITERAL(14, 150, 30), // "on_pushButton_clearAll_clicked"
QT_MOC_LITERAL(15, 181, 19), // "on_treeView_clicked"
QT_MOC_LITERAL(16, 201, 11), // "QModelIndex"
QT_MOC_LITERAL(17, 213, 5), // "index"
QT_MOC_LITERAL(18, 219, 31), // "runBest_Orientation_calculation"
QT_MOC_LITERAL(19, 251, 31), // "runDeformation_supportLess_ASAP"
QT_MOC_LITERAL(20, 283, 41), // "runDeformation_strengthReinfo..."
QT_MOC_LITERAL(21, 325, 34), // "runDeformation_surfaceQuality..."
QT_MOC_LITERAL(22, 360, 25), // "runDeformation_SL_SQ_ASAP"
QT_MOC_LITERAL(23, 386, 25), // "runDeformation_SR_SQ_ASAP"
QT_MOC_LITERAL(24, 412, 25), // "runDeformation_SL_SR_ASAP"
QT_MOC_LITERAL(25, 438, 28), // "runDeformation_SL_SR_SQ_ASAP"
QT_MOC_LITERAL(26, 467, 53), // "readStressField_strengthReinf..."
QT_MOC_LITERAL(27, 521, 56), // "deleteFEAselection_strengthRe..."
QT_MOC_LITERAL(28, 578, 52), // "runDeformation_strengthReinfo..."
QT_MOC_LITERAL(29, 631, 18), // "inverseDeformation"
QT_MOC_LITERAL(30, 650, 22), // "curvedLayer_Generation"
QT_MOC_LITERAL(31, 673, 37), // "adaptiveHeight_curvedLayer_Ge..."
QT_MOC_LITERAL(32, 711, 15), // "run_tet2surface"
QT_MOC_LITERAL(33, 727, 19), // "output_IsoLayer_set"
QT_MOC_LITERAL(34, 747, 19), // "output_Toolpath_set"
QT_MOC_LITERAL(35, 767, 24), // "output_vectorVSobjective"
QT_MOC_LITERAL(36, 792, 20), // "output_userWaypoints"
QT_MOC_LITERAL(37, 813, 19), // "output_stress_field"
QT_MOC_LITERAL(38, 833, 20), // "output_Qvector_field"
QT_MOC_LITERAL(39, 854, 27), // "output_ScalarOrHeight_field"
QT_MOC_LITERAL(40, 882, 18), // "output_deformedTet"
QT_MOC_LITERAL(41, 901, 35), // "output_preProcess_waypoints_4..."
QT_MOC_LITERAL(42, 937, 18), // "output_discreteTet"
QT_MOC_LITERAL(43, 956, 22), // "output_discreteTet_obj"
QT_MOC_LITERAL(44, 979, 23), // "output_materialRot_4CAE"
QT_MOC_LITERAL(45, 1003, 23), // "change_isoLayer_Display"
QT_MOC_LITERAL(46, 1027, 21), // "changeWaypointDisplay"
QT_MOC_LITERAL(47, 1049, 20), // "all_isoLayer_Display"
QT_MOC_LITERAL(48, 1070, 15), // "show_ScaleValue"
QT_MOC_LITERAL(49, 1086, 19), // "split_Show_TET_Mesh"
QT_MOC_LITERAL(50, 1106, 37), // "change_maxLayerNum_normalORco..."
QT_MOC_LITERAL(51, 1144, 20), // "special_Draw_Command"
QT_MOC_LITERAL(52, 1165, 14), // "model_ROT_MOVE"
QT_MOC_LITERAL(53, 1180, 21), // "concave_Detect_vector"
QT_MOC_LITERAL(54, 1202, 21), // "concave_Smooth_vector"
QT_MOC_LITERAL(55, 1224, 28), // "concave_Detect_Smooth_vector"
QT_MOC_LITERAL(56, 1253, 23), // "collisionChecking_layer"
QT_MOC_LITERAL(57, 1277, 22), // "reMark_collisionVector"
QT_MOC_LITERAL(58, 1300, 25), // "collisionAware_Flattening"
QT_MOC_LITERAL(59, 1326, 40), // "initial_Guess_SupportEnvelope..."
QT_MOC_LITERAL(60, 1367, 45), // "initial_Guess_SupportEnvelope..."
QT_MOC_LITERAL(61, 1413, 26), // "compatibleLayer_Generation"
QT_MOC_LITERAL(62, 1440, 17), // "mark_OverhangFace"
QT_MOC_LITERAL(63, 1458, 19), // "reMark_OverhangFace"
QT_MOC_LITERAL(64, 1478, 27), // "build_Support_Tree_Skeleton"
QT_MOC_LITERAL(65, 1506, 26), // "generate_slim_supportLayer"
QT_MOC_LITERAL(66, 1533, 19), // "toolPath_Generation"
QT_MOC_LITERAL(67, 1553, 26), // "toolPath_hybrid_Generation"
QT_MOC_LITERAL(68, 1580, 19), // "readGcodeSourceData"
QT_MOC_LITERAL(69, 1600, 17), // "runDHWcalculation"
QT_MOC_LITERAL(70, 1618, 17), // "runSingularityOpt"
QT_MOC_LITERAL(71, 1636, 17), // "runCollisionCheck"
QT_MOC_LITERAL(72, 1654, 23), // "runCollisionElimination"
QT_MOC_LITERAL(73, 1678, 13), // "runWriteGcode"
QT_MOC_LITERAL(74, 1692, 18), // "runGcodeSimulation"
QT_MOC_LITERAL(75, 1711, 21) // "cal_Dist_scanAndmodel"

    },
    "MainWindow\0doTimerGcodeMoving\0\0open\0"
    "save\0saveSelection\0readSelection\0"
    "signalNavigation\0flag\0shiftToOrigin\0"
    "updateTree\0mouseMoveEvent\0QMouseEvent*\0"
    "event\0on_pushButton_clearAll_clicked\0"
    "on_treeView_clicked\0QModelIndex\0index\0"
    "runBest_Orientation_calculation\0"
    "runDeformation_supportLess_ASAP\0"
    "runDeformation_strengthReinforcement_ASAP\0"
    "runDeformation_surfaceQuality_ASAP\0"
    "runDeformation_SL_SQ_ASAP\0"
    "runDeformation_SR_SQ_ASAP\0"
    "runDeformation_SL_SR_ASAP\0"
    "runDeformation_SL_SR_SQ_ASAP\0"
    "readStressField_strengthReinforcement_ASAP_stressLine\0"
    "deleteFEAselection_strengthReinforcement_ASAP_stressLine\0"
    "runDeformation_strengthReinforcement_ASAP_stressLine\0"
    "inverseDeformation\0curvedLayer_Generation\0"
    "adaptiveHeight_curvedLayer_Generation\0"
    "run_tet2surface\0output_IsoLayer_set\0"
    "output_Toolpath_set\0output_vectorVSobjective\0"
    "output_userWaypoints\0output_stress_field\0"
    "output_Qvector_field\0output_ScalarOrHeight_field\0"
    "output_deformedTet\0"
    "output_preProcess_waypoints_4_Robot\0"
    "output_discreteTet\0output_discreteTet_obj\0"
    "output_materialRot_4CAE\0change_isoLayer_Display\0"
    "changeWaypointDisplay\0all_isoLayer_Display\0"
    "show_ScaleValue\0split_Show_TET_Mesh\0"
    "change_maxLayerNum_normalORcompatible\0"
    "special_Draw_Command\0model_ROT_MOVE\0"
    "concave_Detect_vector\0concave_Smooth_vector\0"
    "concave_Detect_Smooth_vector\0"
    "collisionChecking_layer\0reMark_collisionVector\0"
    "collisionAware_Flattening\0"
    "initial_Guess_SupportEnvelope_Generation\0"
    "initial_Guess_SupportEnvelope_Generation_plus\0"
    "compatibleLayer_Generation\0mark_OverhangFace\0"
    "reMark_OverhangFace\0build_Support_Tree_Skeleton\0"
    "generate_slim_supportLayer\0"
    "toolPath_Generation\0toolPath_hybrid_Generation\0"
    "readGcodeSourceData\0runDHWcalculation\0"
    "runSingularityOpt\0runCollisionCheck\0"
    "runCollisionElimination\0runWriteGcode\0"
    "runGcodeSimulation\0cal_Dist_scanAndmodel"
};
#undef QT_MOC_LITERAL

static const uint qt_meta_data_MainWindow[] = {

 // content:
       8,       // revision
       0,       // classname
       0,    0, // classinfo
      69,   14, // methods
       0,    0, // properties
       0,    0, // enums/sets
       0,    0, // constructors
       0,       // flags
       0,       // signalCount

 // slots: name, argc, parameters, tag, flags
       1,    0,  359,    2, 0x0a /* Public */,
       3,    0,  360,    2, 0x08 /* Private */,
       4,    0,  361,    2, 0x08 /* Private */,
       5,    0,  362,    2, 0x08 /* Private */,
       6,    0,  363,    2, 0x08 /* Private */,
       7,    1,  364,    2, 0x08 /* Private */,
       9,    0,  367,    2, 0x08 /* Private */,
      10,    0,  368,    2, 0x08 /* Private */,
      11,    1,  369,    2, 0x08 /* Private */,
      14,    0,  372,    2, 0x08 /* Private */,
      15,    1,  373,    2, 0x08 /* Private */,
      18,    0,  376,    2, 0x08 /* Private */,
      19,    0,  377,    2, 0x08 /* Private */,
      20,    0,  378,    2, 0x08 /* Private */,
      21,    0,  379,    2, 0x08 /* Private */,
      22,    0,  380,    2, 0x08 /* Private */,
      23,    0,  381,    2, 0x08 /* Private */,
      24,    0,  382,    2, 0x08 /* Private */,
      25,    0,  383,    2, 0x08 /* Private */,
      26,    0,  384,    2, 0x08 /* Private */,
      27,    0,  385,    2, 0x08 /* Private */,
      28,    0,  386,    2, 0x08 /* Private */,
      29,    0,  387,    2, 0x08 /* Private */,
      30,    0,  388,    2, 0x08 /* Private */,
      31,    0,  389,    2, 0x08 /* Private */,
      32,    0,  390,    2, 0x08 /* Private */,
      33,    0,  391,    2, 0x08 /* Private */,
      34,    0,  392,    2, 0x08 /* Private */,
      35,    0,  393,    2, 0x08 /* Private */,
      36,    0,  394,    2, 0x08 /* Private */,
      37,    0,  395,    2, 0x08 /* Private */,
      38,    0,  396,    2, 0x08 /* Private */,
      39,    0,  397,    2, 0x08 /* Private */,
      40,    0,  398,    2, 0x08 /* Private */,
      41,    0,  399,    2, 0x08 /* Private */,
      42,    0,  400,    2, 0x08 /* Private */,
      43,    0,  401,    2, 0x08 /* Private */,
      44,    0,  402,    2, 0x08 /* Private */,
      45,    0,  403,    2, 0x08 /* Private */,
      46,    0,  404,    2, 0x08 /* Private */,
      47,    0,  405,    2, 0x08 /* Private */,
      48,    0,  406,    2, 0x08 /* Private */,
      49,    0,  407,    2, 0x08 /* Private */,
      50,    0,  408,    2, 0x08 /* Private */,
      51,    0,  409,    2, 0x08 /* Private */,
      52,    0,  410,    2, 0x08 /* Private */,
      53,    0,  411,    2, 0x08 /* Private */,
      54,    0,  412,    2, 0x08 /* Private */,
      55,    0,  413,    2, 0x08 /* Private */,
      56,    0,  414,    2, 0x08 /* Private */,
      57,    0,  415,    2, 0x08 /* Private */,
      58,    0,  416,    2, 0x08 /* Private */,
      59,    0,  417,    2, 0x08 /* Private */,
      60,    0,  418,    2, 0x08 /* Private */,
      61,    0,  419,    2, 0x08 /* Private */,
      62,    0,  420,    2, 0x08 /* Private */,
      63,    0,  421,    2, 0x08 /* Private */,
      64,    0,  422,    2, 0x08 /* Private */,
      65,    0,  423,    2, 0x08 /* Private */,
      66,    0,  424,    2, 0x08 /* Private */,
      67,    0,  425,    2, 0x08 /* Private */,
      68,    0,  426,    2, 0x08 /* Private */,
      69,    0,  427,    2, 0x08 /* Private */,
      70,    0,  428,    2, 0x08 /* Private */,
      71,    0,  429,    2, 0x08 /* Private */,
      72,    0,  430,    2, 0x08 /* Private */,
      73,    0,  431,    2, 0x08 /* Private */,
      74,    0,  432,    2, 0x08 /* Private */,
      75,    0,  433,    2, 0x08 /* Private */,

 // slots: parameters
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Bool,
    QMetaType::Void, QMetaType::Int,    8,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void, 0x80000000 | 12,   13,
    QMetaType::Void,
    QMetaType::Void, 0x80000000 | 16,   17,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,

       0        // eod
};

void MainWindow::qt_static_metacall(QObject *_o, QMetaObject::Call _c, int _id, void **_a)
{
    if (_c == QMetaObject::InvokeMetaMethod) {
        auto *_t = static_cast<MainWindow *>(_o);
        Q_UNUSED(_t)
        switch (_id) {
        case 0: _t->doTimerGcodeMoving(); break;
        case 1: _t->open(); break;
        case 2: _t->save(); break;
        case 3: _t->saveSelection(); break;
        case 4: { bool _r = _t->readSelection();
            if (_a[0]) *reinterpret_cast< bool*>(_a[0]) = std::move(_r); }  break;
        case 5: _t->signalNavigation((*reinterpret_cast< int(*)>(_a[1]))); break;
        case 6: _t->shiftToOrigin(); break;
        case 7: _t->updateTree(); break;
        case 8: _t->mouseMoveEvent((*reinterpret_cast< QMouseEvent*(*)>(_a[1]))); break;
        case 9: _t->on_pushButton_clearAll_clicked(); break;
        case 10: _t->on_treeView_clicked((*reinterpret_cast< const QModelIndex(*)>(_a[1]))); break;
        case 11: _t->runBest_Orientation_calculation(); break;
        case 12: _t->runDeformation_supportLess_ASAP(); break;
        case 13: _t->runDeformation_strengthReinforcement_ASAP(); break;
        case 14: _t->runDeformation_surfaceQuality_ASAP(); break;
        case 15: _t->runDeformation_SL_SQ_ASAP(); break;
        case 16: _t->runDeformation_SR_SQ_ASAP(); break;
        case 17: _t->runDeformation_SL_SR_ASAP(); break;
        case 18: _t->runDeformation_SL_SR_SQ_ASAP(); break;
        case 19: _t->readStressField_strengthReinforcement_ASAP_stressLine(); break;
        case 20: _t->deleteFEAselection_strengthReinforcement_ASAP_stressLine(); break;
        case 21: _t->runDeformation_strengthReinforcement_ASAP_stressLine(); break;
        case 22: _t->inverseDeformation(); break;
        case 23: _t->curvedLayer_Generation(); break;
        case 24: _t->adaptiveHeight_curvedLayer_Generation(); break;
        case 25: _t->run_tet2surface(); break;
        case 26: _t->output_IsoLayer_set(); break;
        case 27: _t->output_Toolpath_set(); break;
        case 28: _t->output_vectorVSobjective(); break;
        case 29: _t->output_userWaypoints(); break;
        case 30: _t->output_stress_field(); break;
        case 31: _t->output_Qvector_field(); break;
        case 32: _t->output_ScalarOrHeight_field(); break;
        case 33: _t->output_deformedTet(); break;
        case 34: _t->output_preProcess_waypoints_4_Robot(); break;
        case 35: _t->output_discreteTet(); break;
        case 36: _t->output_discreteTet_obj(); break;
        case 37: _t->output_materialRot_4CAE(); break;
        case 38: _t->change_isoLayer_Display(); break;
        case 39: _t->changeWaypointDisplay(); break;
        case 40: _t->all_isoLayer_Display(); break;
        case 41: _t->show_ScaleValue(); break;
        case 42: _t->split_Show_TET_Mesh(); break;
        case 43: _t->change_maxLayerNum_normalORcompatible(); break;
        case 44: _t->special_Draw_Command(); break;
        case 45: _t->model_ROT_MOVE(); break;
        case 46: _t->concave_Detect_vector(); break;
        case 47: _t->concave_Smooth_vector(); break;
        case 48: _t->concave_Detect_Smooth_vector(); break;
        case 49: _t->collisionChecking_layer(); break;
        case 50: _t->reMark_collisionVector(); break;
        case 51: _t->collisionAware_Flattening(); break;
        case 52: _t->initial_Guess_SupportEnvelope_Generation(); break;
        case 53: _t->initial_Guess_SupportEnvelope_Generation_plus(); break;
        case 54: _t->compatibleLayer_Generation(); break;
        case 55: _t->mark_OverhangFace(); break;
        case 56: _t->reMark_OverhangFace(); break;
        case 57: _t->build_Support_Tree_Skeleton(); break;
        case 58: _t->generate_slim_supportLayer(); break;
        case 59: _t->toolPath_Generation(); break;
        case 60: _t->toolPath_hybrid_Generation(); break;
        case 61: _t->readGcodeSourceData(); break;
        case 62: _t->runDHWcalculation(); break;
        case 63: _t->runSingularityOpt(); break;
        case 64: _t->runCollisionCheck(); break;
        case 65: _t->runCollisionElimination(); break;
        case 66: _t->runWriteGcode(); break;
        case 67: _t->runGcodeSimulation(); break;
        case 68: _t->cal_Dist_scanAndmodel(); break;
        default: ;
        }
    }
}

QT_INIT_METAOBJECT const QMetaObject MainWindow::staticMetaObject = { {
    &QMainWindow::staticMetaObject,
    qt_meta_stringdata_MainWindow.data,
    qt_meta_data_MainWindow,
    qt_static_metacall,
    nullptr,
    nullptr
} };


const QMetaObject *MainWindow::metaObject() const
{
    return QObject::d_ptr->metaObject ? QObject::d_ptr->dynamicMetaObject() : &staticMetaObject;
}

void *MainWindow::qt_metacast(const char *_clname)
{
    if (!_clname) return nullptr;
    if (!strcmp(_clname, qt_meta_stringdata_MainWindow.stringdata0))
        return static_cast<void*>(this);
    return QMainWindow::qt_metacast(_clname);
}

int MainWindow::qt_metacall(QMetaObject::Call _c, int _id, void **_a)
{
    _id = QMainWindow::qt_metacall(_c, _id, _a);
    if (_id < 0)
        return _id;
    if (_c == QMetaObject::InvokeMetaMethod) {
        if (_id < 69)
            qt_static_metacall(this, _c, _id, _a);
        _id -= 69;
    } else if (_c == QMetaObject::RegisterMethodArgumentMetaType) {
        if (_id < 69)
            *reinterpret_cast<int*>(_a[0]) = -1;
        _id -= 69;
    }
    return _id;
}
QT_WARNING_POP
QT_END_MOC_NAMESPACE
