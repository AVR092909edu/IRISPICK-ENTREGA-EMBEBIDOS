# -*- coding: utf-8 -*-

################################################################################
## Form generated from reading UI file 'hmi_rgb.ui'
##
## Created by: Qt User Interface Compiler version 6.11.2
##
## WARNING! All changes made in this file will be lost when recompiling UI file!
################################################################################

from PySide6.QtCore import (QCoreApplication, QDate, QDateTime, QLocale,
    QMetaObject, QObject, QPoint, QRect,
    QSize, QTime, QUrl, Qt)
from PySide6.QtGui import (QBrush, QColor, QConicalGradient, QCursor,
    QFont, QFontDatabase, QGradient, QIcon,
    QImage, QKeySequence, QLinearGradient, QPainter,
    QPalette, QPixmap, QRadialGradient, QTransform)
from PySide6.QtWidgets import (QApplication, QComboBox, QFormLayout, QGraphicsView,
    QGridLayout, QGroupBox, QHBoxLayout, QLabel,
    QMainWindow, QMenuBar, QProgressBar, QPushButton,
    QSizePolicy, QSpacerItem, QStackedWidget, QStatusBar,
    QToolButton, QVBoxLayout, QWidget)

class Ui_MainWindow(object):
    def setupUi(self, MainWindow):
        if not MainWindow.objectName():
            MainWindow.setObjectName(u"MainWindow")
        MainWindow.resize(800, 680)
        self.centralwidget = QWidget(MainWindow)
        self.centralwidget.setObjectName(u"centralwidget")
        self.gridLayout = QGridLayout(self.centralwidget)
        self.gridLayout.setObjectName(u"gridLayout")
        self.layoutPrincipal = QVBoxLayout()
        self.layoutPrincipal.setObjectName(u"layoutPrincipal")
        self.layoutPrincipal.setContentsMargins(0, 0, 0, 0)
        self.stackedWidget = QStackedWidget(self.centralwidget)
        self.stackedWidget.setObjectName(u"stackedWidget")
        self.page_inicio = QWidget()
        self.page_inicio.setObjectName(u"page_inicio")
        self.layoutInicio = QGridLayout(self.page_inicio)
        self.layoutInicio.setObjectName(u"layoutInicio")
        self.layoutInicio.setHorizontalSpacing(24)
        self.layoutInicio.setVerticalSpacing(12)
        self.layoutInicio.setContentsMargins(22, 18, 22, 20)
        self.label_eligeunmodo = QLabel(self.page_inicio)
        self.label_eligeunmodo.setObjectName(u"label_eligeunmodo")
        font = QFont()
        font.setFamilies([u"Terminal"])
        font.setPointSize(23)
        font.setBold(True)
        self.label_eligeunmodo.setFont(font)
        self.label_eligeunmodo.setAlignment(Qt.AlignCenter)
        self.label_eligeunmodo.setWordWrap(True)

        self.layoutInicio.addWidget(self.label_eligeunmodo, 0, 0, 1, 2)

        self.img_apilado = QLabel(self.page_inicio)
        self.img_apilado.setObjectName(u"img_apilado")
        sizePolicy = QSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        sizePolicy.setHorizontalStretch(0)
        sizePolicy.setVerticalStretch(0)
        sizePolicy.setHeightForWidth(self.img_apilado.sizePolicy().hasHeightForWidth())
        self.img_apilado.setSizePolicy(sizePolicy)
        self.img_apilado.setMinimumSize(QSize(180, 230))
        self.img_apilado.setStyleSheet(u"QLabel { background: #e8e8e8; border: 1px dashed #aaaaaa; color: #555555; }")
        self.img_apilado.setAlignment(Qt.AlignCenter)

        self.layoutInicio.addWidget(self.img_apilado, 1, 0, 1, 1)

        self.img_paletizado = QLabel(self.page_inicio)
        self.img_paletizado.setObjectName(u"img_paletizado")
        sizePolicy.setHeightForWidth(self.img_paletizado.sizePolicy().hasHeightForWidth())
        self.img_paletizado.setSizePolicy(sizePolicy)
        self.img_paletizado.setMinimumSize(QSize(180, 230))
        self.img_paletizado.setStyleSheet(u"QLabel { background: #e8e8e8; border: 1px dashed #aaaaaa; color: #555555; }")
        self.img_paletizado.setAlignment(Qt.AlignCenter)

        self.layoutInicio.addWidget(self.img_paletizado, 1, 1, 1, 1)

        self.btn_apilar = QPushButton(self.page_inicio)
        self.btn_apilar.setObjectName(u"btn_apilar")
        self.btn_apilar.setMinimumSize(QSize(0, 54))
        font1 = QFont()
        font1.setFamilies([u"Terminal"])
        font1.setPointSize(16)
        self.btn_apilar.setFont(font1)
        self.btn_apilar.setStyleSheet(u"QPushButton { background: #d4d4d4; border: 2px solid #8c8c8c; }QPushButton:hover { background: #c2c2c2; }")

        self.layoutInicio.addWidget(self.btn_apilar, 2, 0, 1, 1)

        self.btn_paletizado = QPushButton(self.page_inicio)
        self.btn_paletizado.setObjectName(u"btn_paletizado")
        self.btn_paletizado.setMinimumSize(QSize(0, 54))
        self.btn_paletizado.setFont(font1)
        self.btn_paletizado.setStyleSheet(u"QPushButton { background: #d4d4d4; border: 2px solid #8c8c8c; }QPushButton:hover { background: #c2c2c2; }")

        self.layoutInicio.addWidget(self.btn_paletizado, 2, 1, 1, 1)

        self.btn_administrar = QPushButton(self.page_inicio)
        self.btn_administrar.setObjectName(u"btn_administrar")
        self.btn_administrar.setMinimumSize(QSize(0, 44))
        font2 = QFont()
        font2.setFamilies([u"Terminal"])
        font2.setPointSize(14)
        self.btn_administrar.setFont(font2)
        self.btn_administrar.setStyleSheet(u"QPushButton { background: #bdb5df; border: 2px solid #8a80b5; }QPushButton:hover { background: #a69bce; }")

        self.layoutInicio.addWidget(self.btn_administrar, 3, 0, 1, 2)

        self.lbl_conexion_inicio = QLabel(self.page_inicio)
        self.lbl_conexion_inicio.setObjectName(u"lbl_conexion_inicio")
        font3 = QFont()
        font3.setFamilies([u"Terminal"])
        font3.setPointSize(10)
        font3.setBold(True)
        self.lbl_conexion_inicio.setFont(font3)
        self.lbl_conexion_inicio.setAlignment(Qt.AlignCenter)

        self.layoutInicio.addWidget(self.lbl_conexion_inicio, 4, 0, 1, 2)

        self.stackedWidget.addWidget(self.page_inicio)
        self.page_apilar = QWidget()
        self.page_apilar.setObjectName(u"page_apilar")
        self.layoutPagina_apilar = QVBoxLayout(self.page_apilar)
        self.layoutPagina_apilar.setSpacing(15)
        self.layoutPagina_apilar.setObjectName(u"layoutPagina_apilar")
        self.layoutPagina_apilar.setContentsMargins(22, 16, 22, 18)
        self.label_eligisteapilar = QLabel(self.page_apilar)
        self.label_eligisteapilar.setObjectName(u"label_eligisteapilar")
        self.label_eligisteapilar.setFont(font)
        self.label_eligisteapilar.setAlignment(Qt.AlignCenter)
        self.label_eligisteapilar.setWordWrap(True)

        self.layoutPagina_apilar.addWidget(self.label_eligisteapilar)

        self.layoutCuerpo_apilar = QHBoxLayout()
        self.layoutCuerpo_apilar.setSpacing(24)
        self.layoutCuerpo_apilar.setObjectName(u"layoutCuerpo_apilar")
        self.layoutCuerpo_apilar.setContentsMargins(0, 0, 0, 0)
        self.layoutColores_apilar = QVBoxLayout()
        self.layoutColores_apilar.setSpacing(11)
        self.layoutColores_apilar.setObjectName(u"layoutColores_apilar")
        self.layoutColores_apilar.setContentsMargins(0, 0, 0, 0)
        self.btn_apilarazul = QPushButton(self.page_apilar)
        self.btn_apilarazul.setObjectName(u"btn_apilarazul")
        self.btn_apilarazul.setMinimumSize(QSize(0, 51))
        font4 = QFont()
        font4.setFamilies([u"Terminal"])
        font4.setPointSize(17)
        self.btn_apilarazul.setFont(font4)
        self.btn_apilarazul.setStyleSheet(u"QPushButton { background-color: #55aaff; border: 2px solid #666666; border-radius: 2px; }QPushButton:checked { border: 4px solid #32265f; }QPushButton:hover { border-color: #32265f; }")
        self.btn_apilarazul.setCheckable(True)

        self.layoutColores_apilar.addWidget(self.btn_apilarazul)

        self.btn_apilarverde = QPushButton(self.page_apilar)
        self.btn_apilarverde.setObjectName(u"btn_apilarverde")
        self.btn_apilarverde.setMinimumSize(QSize(0, 51))
        self.btn_apilarverde.setFont(font4)
        self.btn_apilarverde.setStyleSheet(u"QPushButton { background-color: #55aa00; border: 2px solid #666666; border-radius: 2px; }QPushButton:checked { border: 4px solid #32265f; }QPushButton:hover { border-color: #32265f; }")
        self.btn_apilarverde.setCheckable(True)

        self.layoutColores_apilar.addWidget(self.btn_apilarverde)

        self.btn_apilarrojo = QPushButton(self.page_apilar)
        self.btn_apilarrojo.setObjectName(u"btn_apilarrojo")
        self.btn_apilarrojo.setMinimumSize(QSize(0, 51))
        self.btn_apilarrojo.setFont(font4)
        self.btn_apilarrojo.setStyleSheet(u"QPushButton { background-color: #f06654; border: 2px solid #666666; border-radius: 2px; }QPushButton:checked { border: 4px solid #32265f; }QPushButton:hover { border-color: #32265f; }")
        self.btn_apilarrojo.setCheckable(True)

        self.layoutColores_apilar.addWidget(self.btn_apilarrojo)

        self.espaciadorColores_apilar = QSpacerItem(20, 20, QSizePolicy.Policy.Minimum, QSizePolicy.Policy.Expanding)

        self.layoutColores_apilar.addItem(self.espaciadorColores_apilar)


        self.layoutCuerpo_apilar.addLayout(self.layoutColores_apilar)

        self.contenedor_grid_apilar = QWidget(self.page_apilar)
        self.contenedor_grid_apilar.setObjectName(u"contenedor_grid_apilar")
        sizePolicy1 = QSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        sizePolicy1.setHorizontalStretch(1)
        sizePolicy1.setVerticalStretch(0)
        sizePolicy1.setHeightForWidth(self.contenedor_grid_apilar.sizePolicy().hasHeightForWidth())
        self.contenedor_grid_apilar.setSizePolicy(sizePolicy1)
        self.contenedor_grid_apilar.setMinimumSize(QSize(210, 260))

        self.layoutCuerpo_apilar.addWidget(self.contenedor_grid_apilar)


        self.layoutPagina_apilar.addLayout(self.layoutCuerpo_apilar)

        self.layoutPie_apilar = QHBoxLayout()
        self.layoutPie_apilar.setSpacing(24)
        self.layoutPie_apilar.setObjectName(u"layoutPie_apilar")
        self.btn_apilarback = QPushButton(self.page_apilar)
        self.btn_apilarback.setObjectName(u"btn_apilarback")
        self.btn_apilarback.setMinimumSize(QSize(150, 52))
        self.btn_apilarback.setFont(font1)
        self.btn_apilarback.setStyleSheet(u"QPushButton { background: #c8c8c8; border: 2px solid #a2a2a2; }QPushButton:hover { background: #b7b7b7; }")

        self.layoutPie_apilar.addWidget(self.btn_apilarback)

        self.btn_apilaraceptar = QPushButton(self.page_apilar)
        self.btn_apilaraceptar.setObjectName(u"btn_apilaraceptar")
        self.btn_apilaraceptar.setMinimumSize(QSize(0, 52))
        self.btn_apilaraceptar.setFont(font1)
        self.btn_apilaraceptar.setStyleSheet(u"QPushButton { background-color: #bdb5df; border: 2px solid #8a80b5; }QPushButton:hover { background-color: #a69bce; }")

        self.layoutPie_apilar.addWidget(self.btn_apilaraceptar)


        self.layoutPagina_apilar.addLayout(self.layoutPie_apilar)

        self.stackedWidget.addWidget(self.page_apilar)
        self.page_paletizar = QWidget()
        self.page_paletizar.setObjectName(u"page_paletizar")
        self.layoutPagina_paletizar = QVBoxLayout(self.page_paletizar)
        self.layoutPagina_paletizar.setSpacing(15)
        self.layoutPagina_paletizar.setObjectName(u"layoutPagina_paletizar")
        self.layoutPagina_paletizar.setContentsMargins(22, 16, 22, 18)
        self.label_eligistepaletizar = QLabel(self.page_paletizar)
        self.label_eligistepaletizar.setObjectName(u"label_eligistepaletizar")
        self.label_eligistepaletizar.setFont(font)
        self.label_eligistepaletizar.setAlignment(Qt.AlignCenter)
        self.label_eligistepaletizar.setWordWrap(True)

        self.layoutPagina_paletizar.addWidget(self.label_eligistepaletizar)

        self.layoutCuerpo_paletizar = QHBoxLayout()
        self.layoutCuerpo_paletizar.setSpacing(24)
        self.layoutCuerpo_paletizar.setObjectName(u"layoutCuerpo_paletizar")
        self.layoutCuerpo_paletizar.setContentsMargins(0, 0, 0, 0)
        self.layoutColores_paletizar = QVBoxLayout()
        self.layoutColores_paletizar.setSpacing(11)
        self.layoutColores_paletizar.setObjectName(u"layoutColores_paletizar")
        self.layoutColores_paletizar.setContentsMargins(0, 0, 0, 0)
        self.btn_paletizarazul = QPushButton(self.page_paletizar)
        self.btn_paletizarazul.setObjectName(u"btn_paletizarazul")
        self.btn_paletizarazul.setMinimumSize(QSize(0, 51))
        self.btn_paletizarazul.setFont(font4)
        self.btn_paletizarazul.setStyleSheet(u"QPushButton { background-color: #55aaff; border: 2px solid #666666; border-radius: 2px; }QPushButton:checked { border: 4px solid #32265f; }QPushButton:hover { border-color: #32265f; }")
        self.btn_paletizarazul.setCheckable(True)

        self.layoutColores_paletizar.addWidget(self.btn_paletizarazul)

        self.btn_paletizarverde = QPushButton(self.page_paletizar)
        self.btn_paletizarverde.setObjectName(u"btn_paletizarverde")
        self.btn_paletizarverde.setMinimumSize(QSize(0, 51))
        self.btn_paletizarverde.setFont(font4)
        self.btn_paletizarverde.setStyleSheet(u"QPushButton { background-color: #55aa00; border: 2px solid #666666; border-radius: 2px; }QPushButton:checked { border: 4px solid #32265f; }QPushButton:hover { border-color: #32265f; }")
        self.btn_paletizarverde.setCheckable(True)

        self.layoutColores_paletizar.addWidget(self.btn_paletizarverde)

        self.btn_paletizarrojo = QPushButton(self.page_paletizar)
        self.btn_paletizarrojo.setObjectName(u"btn_paletizarrojo")
        self.btn_paletizarrojo.setMinimumSize(QSize(0, 51))
        self.btn_paletizarrojo.setFont(font4)
        self.btn_paletizarrojo.setStyleSheet(u"QPushButton { background-color: #f06654; border: 2px solid #666666; border-radius: 2px; }QPushButton:checked { border: 4px solid #32265f; }QPushButton:hover { border-color: #32265f; }")
        self.btn_paletizarrojo.setCheckable(True)

        self.layoutColores_paletizar.addWidget(self.btn_paletizarrojo)

        self.espaciadorColores_paletizar = QSpacerItem(20, 20, QSizePolicy.Policy.Minimum, QSizePolicy.Policy.Expanding)

        self.layoutColores_paletizar.addItem(self.espaciadorColores_paletizar)


        self.layoutCuerpo_paletizar.addLayout(self.layoutColores_paletizar)

        self.contenedor_grid_paletizar = QWidget(self.page_paletizar)
        self.contenedor_grid_paletizar.setObjectName(u"contenedor_grid_paletizar")
        sizePolicy1.setHeightForWidth(self.contenedor_grid_paletizar.sizePolicy().hasHeightForWidth())
        self.contenedor_grid_paletizar.setSizePolicy(sizePolicy1)
        self.contenedor_grid_paletizar.setMinimumSize(QSize(210, 260))

        self.layoutCuerpo_paletizar.addWidget(self.contenedor_grid_paletizar)


        self.layoutPagina_paletizar.addLayout(self.layoutCuerpo_paletizar)

        self.layoutPie_paletizar = QHBoxLayout()
        self.layoutPie_paletizar.setSpacing(24)
        self.layoutPie_paletizar.setObjectName(u"layoutPie_paletizar")
        self.bt_paletizarback = QPushButton(self.page_paletizar)
        self.bt_paletizarback.setObjectName(u"bt_paletizarback")
        self.bt_paletizarback.setMinimumSize(QSize(150, 52))
        self.bt_paletizarback.setFont(font1)
        self.bt_paletizarback.setStyleSheet(u"QPushButton { background: #c8c8c8; border: 2px solid #a2a2a2; }QPushButton:hover { background: #b7b7b7; }")

        self.layoutPie_paletizar.addWidget(self.bt_paletizarback)

        self.btn_paletizaraceptar = QPushButton(self.page_paletizar)
        self.btn_paletizaraceptar.setObjectName(u"btn_paletizaraceptar")
        self.btn_paletizaraceptar.setMinimumSize(QSize(0, 52))
        self.btn_paletizaraceptar.setFont(font1)
        self.btn_paletizaraceptar.setStyleSheet(u"QPushButton { background-color: #bdb5df; border: 2px solid #8a80b5; }QPushButton:hover { background-color: #a69bce; }")

        self.layoutPie_paletizar.addWidget(self.btn_paletizaraceptar)


        self.layoutPagina_paletizar.addLayout(self.layoutPie_paletizar)

        self.stackedWidget.addWidget(self.page_paletizar)
        self.page_proceso = QWidget()
        self.page_proceso.setObjectName(u"page_proceso")
        self.layoutProceso = QVBoxLayout(self.page_proceso)
        self.layoutProceso.setSpacing(14)
        self.layoutProceso.setObjectName(u"layoutProceso")
        self.layoutProceso.setContentsMargins(30, 20, 30, 20)
        self.label_tueleccionestaenproceso = QLabel(self.page_proceso)
        self.label_tueleccionestaenproceso.setObjectName(u"label_tueleccionestaenproceso")
        self.label_tueleccionestaenproceso.setFont(font)
        self.label_tueleccionestaenproceso.setStyleSheet(u"background-color: #dcfefe; padding: 14px;")
        self.label_tueleccionestaenproceso.setAlignment(Qt.AlignCenter)
        self.label_tueleccionestaenproceso.setWordWrap(True)

        self.layoutProceso.addWidget(self.label_tueleccionestaenproceso)

        self.layoutAnimacion = QHBoxLayout()
        self.layoutAnimacion.setSpacing(20)
        self.layoutAnimacion.setObjectName(u"layoutAnimacion")
        self.graphicsView = QGraphicsView(self.page_proceso)
        self.graphicsView.setObjectName(u"graphicsView")
        self.graphicsView.setMinimumSize(QSize(190, 190))
        self.graphicsView.setMaximumSize(QSize(260, 16777215))
        self.graphicsView.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.graphicsView.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)

        self.layoutAnimacion.addWidget(self.graphicsView)

        self.layoutInfoProceso = QVBoxLayout()
        self.layoutInfoProceso.setObjectName(u"layoutInfoProceso")
        self.lbl_modo_proceso = QLabel(self.page_proceso)
        self.lbl_modo_proceso.setObjectName(u"lbl_modo_proceso")
        font5 = QFont()
        font5.setFamilies([u"Terminal"])
        font5.setPointSize(12)
        font5.setBold(True)
        self.lbl_modo_proceso.setFont(font5)
        self.lbl_modo_proceso.setWordWrap(True)

        self.layoutInfoProceso.addWidget(self.lbl_modo_proceso)

        self.lbl_paso = QLabel(self.page_proceso)
        self.lbl_paso.setObjectName(u"lbl_paso")
        font6 = QFont()
        font6.setFamilies([u"Terminal"])
        font6.setPointSize(11)
        self.lbl_paso.setFont(font6)
        self.lbl_paso.setWordWrap(True)

        self.layoutInfoProceso.addWidget(self.lbl_paso)

        self.lbl_fase = QLabel(self.page_proceso)
        self.lbl_fase.setObjectName(u"lbl_fase")
        self.lbl_fase.setFont(font6)
        self.lbl_fase.setWordWrap(True)

        self.layoutInfoProceso.addWidget(self.lbl_fase)

        self.lbl_bomba = QLabel(self.page_proceso)
        self.lbl_bomba.setObjectName(u"lbl_bomba")
        self.lbl_bomba.setFont(font6)
        self.lbl_bomba.setWordWrap(True)

        self.layoutInfoProceso.addWidget(self.lbl_bomba)

        self.espaciadorInfo = QSpacerItem(20, 20, QSizePolicy.Policy.Minimum, QSizePolicy.Policy.Expanding)

        self.layoutInfoProceso.addItem(self.espaciadorInfo)


        self.layoutAnimacion.addLayout(self.layoutInfoProceso)


        self.layoutProceso.addLayout(self.layoutAnimacion)

        self.progressBar = QProgressBar(self.page_proceso)
        self.progressBar.setObjectName(u"progressBar")
        self.progressBar.setMinimumSize(QSize(0, 35))
        self.progressBar.setStyleSheet(u"QProgressBar { border: 2px solid #888888; border-radius: 3px; text-align: center; background: #eeeeee; }QProgressBar::chunk { background-color: #6960a8; }")
        self.progressBar.setValue(0)

        self.layoutProceso.addWidget(self.progressBar)

        self.label_mnsjaviso1 = QLabel(self.page_proceso)
        self.label_mnsjaviso1.setObjectName(u"label_mnsjaviso1")
        self.label_mnsjaviso1.setFont(font3)
        self.label_mnsjaviso1.setAlignment(Qt.AlignCenter)

        self.layoutProceso.addWidget(self.label_mnsjaviso1)

        self.label_mnsjaviso2 = QLabel(self.page_proceso)
        self.label_mnsjaviso2.setObjectName(u"label_mnsjaviso2")
        self.label_mnsjaviso2.setFont(font3)
        self.label_mnsjaviso2.setAlignment(Qt.AlignCenter)

        self.layoutProceso.addWidget(self.label_mnsjaviso2)

        self.layoutStop = QHBoxLayout()
        self.layoutStop.setObjectName(u"layoutStop")
        self.espStopIzq = QSpacerItem(20, 20, QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Minimum)

        self.layoutStop.addItem(self.espStopIzq)

        self.btn_stop = QPushButton(self.page_proceso)
        self.btn_stop.setObjectName(u"btn_stop")
        self.btn_stop.setMinimumSize(QSize(180, 58))
        font7 = QFont()
        font7.setFamilies([u"Terminal"])
        font7.setPointSize(17)
        font7.setBold(True)
        self.btn_stop.setFont(font7)
        self.btn_stop.setStyleSheet(u"QPushButton { background: #e64a4a; border: 2px solid #9e2424; color: #111111; }QPushButton:hover { background: #d93434; }")

        self.layoutStop.addWidget(self.btn_stop)

        self.espStopDer = QSpacerItem(20, 20, QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Minimum)

        self.layoutStop.addItem(self.espStopDer)


        self.layoutProceso.addLayout(self.layoutStop)

        self.stackedWidget.addWidget(self.page_proceso)
        self.page_admin = QWidget()
        self.page_admin.setObjectName(u"page_admin")
        self.layoutAdmin = QVBoxLayout(self.page_admin)
        self.layoutAdmin.setSpacing(16)
        self.layoutAdmin.setObjectName(u"layoutAdmin")
        self.layoutAdmin.setContentsMargins(30, 20, 30, 20)
        self.label_administrar = QLabel(self.page_admin)
        self.label_administrar.setObjectName(u"label_administrar")
        self.label_administrar.setFont(font)
        self.label_administrar.setAlignment(Qt.AlignCenter)
        self.label_administrar.setWordWrap(True)

        self.layoutAdmin.addWidget(self.label_administrar)

        self.grupo_com = QGroupBox(self.page_admin)
        self.grupo_com.setObjectName(u"grupo_com")
        self.grupo_com.setFont(font5)
        self.layoutFormCom = QFormLayout(self.grupo_com)
        self.layoutFormCom.setObjectName(u"layoutFormCom")
        self.lbl_t_puerto = QLabel(self.grupo_com)
        self.lbl_t_puerto.setObjectName(u"lbl_t_puerto")
        font8 = QFont()
        font8.setFamilies([u"Terminal"])
        font8.setPointSize(12)
        self.lbl_t_puerto.setFont(font8)
        self.lbl_t_puerto.setWordWrap(True)

        self.layoutFormCom.setWidget(0, QFormLayout.ItemRole.LabelRole, self.lbl_t_puerto)

        self.layoutPuerto = QHBoxLayout()
        self.layoutPuerto.setObjectName(u"layoutPuerto")
        self.cmb_puertos = QComboBox(self.grupo_com)
        self.cmb_puertos.setObjectName(u"cmb_puertos")
        self.cmb_puertos.setMinimumSize(QSize(220, 0))

        self.layoutPuerto.addWidget(self.cmb_puertos)

        self.btn_refrescar = QToolButton(self.grupo_com)
        self.btn_refrescar.setObjectName(u"btn_refrescar")

        self.layoutPuerto.addWidget(self.btn_refrescar)


        self.layoutFormCom.setLayout(0, QFormLayout.ItemRole.FieldRole, self.layoutPuerto)

        self.lbl_t_baudios = QLabel(self.grupo_com)
        self.lbl_t_baudios.setObjectName(u"lbl_t_baudios")
        self.lbl_t_baudios.setFont(font8)
        self.lbl_t_baudios.setWordWrap(True)

        self.layoutFormCom.setWidget(1, QFormLayout.ItemRole.LabelRole, self.lbl_t_baudios)

        self.cmb_baudios = QComboBox(self.grupo_com)
        self.cmb_baudios.addItem("")
        self.cmb_baudios.addItem("")
        self.cmb_baudios.addItem("")
        self.cmb_baudios.setObjectName(u"cmb_baudios")

        self.layoutFormCom.setWidget(1, QFormLayout.ItemRole.FieldRole, self.cmb_baudios)

        self.lbl_t_estado = QLabel(self.grupo_com)
        self.lbl_t_estado.setObjectName(u"lbl_t_estado")
        self.lbl_t_estado.setFont(font8)
        self.lbl_t_estado.setWordWrap(True)

        self.layoutFormCom.setWidget(2, QFormLayout.ItemRole.LabelRole, self.lbl_t_estado)

        self.lbl_conexion = QLabel(self.grupo_com)
        self.lbl_conexion.setObjectName(u"lbl_conexion")
        self.lbl_conexion.setFont(font5)
        self.lbl_conexion.setWordWrap(True)

        self.layoutFormCom.setWidget(2, QFormLayout.ItemRole.FieldRole, self.lbl_conexion)

        self.btn_conectar = QPushButton(self.grupo_com)
        self.btn_conectar.setObjectName(u"btn_conectar")
        self.btn_conectar.setMinimumSize(QSize(0, 44))
        self.btn_conectar.setFont(font2)
        self.btn_conectar.setStyleSheet(u"QPushButton { background: #bdb5df; border: 2px solid #8a80b5; }QPushButton:hover { background: #a69bce; }")

        self.layoutFormCom.setWidget(3, QFormLayout.ItemRole.SpanningRole, self.btn_conectar)


        self.layoutAdmin.addWidget(self.grupo_com)

        self.lbl_nota_admin = QLabel(self.page_admin)
        self.lbl_nota_admin.setObjectName(u"lbl_nota_admin")
        font9 = QFont()
        font9.setFamilies([u"Terminal"])
        font9.setPointSize(10)
        self.lbl_nota_admin.setFont(font9)
        self.lbl_nota_admin.setWordWrap(True)

        self.layoutAdmin.addWidget(self.lbl_nota_admin)

        self.btn_muestreo = QPushButton(self.page_admin)
        self.btn_muestreo.setObjectName(u"btn_muestreo")
        self.btn_muestreo.setStyleSheet(u"QPushButton { background: #bdb5df; border: 2px solid #8a80b5; font-family: Terminal; font-size: 14pt; min-height: 40px; }\n"
"QPushButton:hover { background: #a69bce; }")

        self.layoutAdmin.addWidget(self.btn_muestreo)

        self.espaciadorAdmin = QSpacerItem(20, 20, QSizePolicy.Policy.Minimum, QSizePolicy.Policy.Expanding)

        self.layoutAdmin.addItem(self.espaciadorAdmin)

        self.btn_adminback = QPushButton(self.page_admin)
        self.btn_adminback.setObjectName(u"btn_adminback")
        self.btn_adminback.setMinimumSize(QSize(150, 52))
        self.btn_adminback.setFont(font1)
        self.btn_adminback.setStyleSheet(u"QPushButton { background: #c8c8c8; border: 2px solid #a2a2a2; }QPushButton:hover { background: #b7b7b7; }")

        self.layoutAdmin.addWidget(self.btn_adminback)

        self.stackedWidget.addWidget(self.page_admin)
        self.page_muestreo = QWidget()
        self.page_muestreo.setObjectName(u"page_muestreo")
        self.gridLayout_2 = QGridLayout(self.page_muestreo)
        self.gridLayout_2.setObjectName(u"gridLayout_2")
        self.layoutMuestreo = QVBoxLayout()
        self.layoutMuestreo.setSpacing(10)
        self.layoutMuestreo.setObjectName(u"layoutMuestreo")
        self.layoutMuestreo.setContentsMargins(0, 0, 0, 0)
        self.label_muestreo = QLabel(self.page_muestreo)
        self.label_muestreo.setObjectName(u"label_muestreo")
        self.label_muestreo.setFont(font)
        self.label_muestreo.setAlignment(Qt.AlignCenter)
        self.label_muestreo.setWordWrap(True)

        self.layoutMuestreo.addWidget(self.label_muestreo)

        self.layoutControlesMuestreo = QHBoxLayout()
        self.layoutControlesMuestreo.setSpacing(10)
        self.layoutControlesMuestreo.setObjectName(u"layoutControlesMuestreo")
        self.lbl_t_periodo = QLabel(self.page_muestreo)
        self.lbl_t_periodo.setObjectName(u"lbl_t_periodo")
        self.lbl_t_periodo.setFont(font8)

        self.layoutControlesMuestreo.addWidget(self.lbl_t_periodo)

        self.cmb_periodo = QComboBox(self.page_muestreo)
        self.cmb_periodo.addItem("")
        self.cmb_periodo.addItem("")
        self.cmb_periodo.addItem("")
        self.cmb_periodo.addItem("")
        self.cmb_periodo.setObjectName(u"cmb_periodo")

        self.layoutControlesMuestreo.addWidget(self.cmb_periodo)

        self.btn_iniciar_muestreo = QPushButton(self.page_muestreo)
        self.btn_iniciar_muestreo.setObjectName(u"btn_iniciar_muestreo")
        self.btn_iniciar_muestreo.setMinimumSize(QSize(0, 40))
        font10 = QFont()
        font10.setFamilies([u"Terminal"])
        font10.setPointSize(13)
        self.btn_iniciar_muestreo.setFont(font10)
        self.btn_iniciar_muestreo.setStyleSheet(u"QPushButton { background: #bdb5df; border: 2px solid #8a80b5; }QPushButton:hover { background: #a69bce; }")

        self.layoutControlesMuestreo.addWidget(self.btn_iniciar_muestreo)

        self.btn_limpiar_muestreo = QPushButton(self.page_muestreo)
        self.btn_limpiar_muestreo.setObjectName(u"btn_limpiar_muestreo")
        self.btn_limpiar_muestreo.setMinimumSize(QSize(0, 40))
        self.btn_limpiar_muestreo.setFont(font10)
        self.btn_limpiar_muestreo.setStyleSheet(u"QPushButton { background: #c8c8c8; border: 2px solid #a2a2a2; }QPushButton:hover { background: #b7b7b7; }")

        self.layoutControlesMuestreo.addWidget(self.btn_limpiar_muestreo)


        self.layoutMuestreo.addLayout(self.layoutControlesMuestreo)

        self.contenedor_grafica = QWidget(self.page_muestreo)
        self.contenedor_grafica.setObjectName(u"contenedor_grafica")
        sizePolicy2 = QSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        sizePolicy2.setHorizontalStretch(0)
        sizePolicy2.setVerticalStretch(1)
        sizePolicy2.setHeightForWidth(self.contenedor_grafica.sizePolicy().hasHeightForWidth())
        self.contenedor_grafica.setSizePolicy(sizePolicy2)
        self.contenedor_grafica.setMinimumSize(QSize(420, 250))

        self.layoutMuestreo.addWidget(self.contenedor_grafica)

        self.layoutManualMuestreo = QHBoxLayout()
        self.layoutManualMuestreo.setSpacing(16)
        self.layoutManualMuestreo.setObjectName(u"layoutManualMuestreo")
        self.btn_suction_muestreo = QPushButton(self.page_muestreo)
        self.btn_suction_muestreo.setObjectName(u"btn_suction_muestreo")
        self.btn_suction_muestreo.setMinimumSize(QSize(0, 44))
        self.btn_suction_muestreo.setFont(font2)
        self.btn_suction_muestreo.setStyleSheet(u"QPushButton { background: #b9f0a8; border: 2px solid #5c9e4a; }QPushButton:hover { background: #a2e38e; }")

        self.layoutManualMuestreo.addWidget(self.btn_suction_muestreo)

        self.btn_stop_muestreo = QPushButton(self.page_muestreo)
        self.btn_stop_muestreo.setObjectName(u"btn_stop_muestreo")
        self.btn_stop_muestreo.setMinimumSize(QSize(0, 44))
        font11 = QFont()
        font11.setFamilies([u"Terminal"])
        font11.setPointSize(14)
        font11.setBold(True)
        self.btn_stop_muestreo.setFont(font11)
        self.btn_stop_muestreo.setStyleSheet(u"QPushButton { background: #e64a4a; border: 2px solid #9e2424; color: #111111; }QPushButton:hover { background: #d93434; }")

        self.layoutManualMuestreo.addWidget(self.btn_stop_muestreo)


        self.layoutMuestreo.addLayout(self.layoutManualMuestreo)

        self.layoutInfoMuestreo = QGridLayout()
        self.layoutInfoMuestreo.setObjectName(u"layoutInfoMuestreo")
        self.lbl_muestras = QLabel(self.page_muestreo)
        self.lbl_muestras.setObjectName(u"lbl_muestras")
        self.lbl_muestras.setFont(font6)

        self.layoutInfoMuestreo.addWidget(self.lbl_muestras, 0, 0, 1, 1)

        self.lbl_tiempo_succion = QLabel(self.page_muestreo)
        self.lbl_tiempo_succion.setObjectName(u"lbl_tiempo_succion")
        self.lbl_tiempo_succion.setFont(font6)

        self.layoutInfoMuestreo.addWidget(self.lbl_tiempo_succion, 0, 1, 1, 1)

        self.lbl_ciclos = QLabel(self.page_muestreo)
        self.lbl_ciclos.setObjectName(u"lbl_ciclos")
        self.lbl_ciclos.setFont(font6)

        self.layoutInfoMuestreo.addWidget(self.lbl_ciclos, 1, 0, 1, 1)

        self.lbl_estado_muestreo = QLabel(self.page_muestreo)
        self.lbl_estado_muestreo.setObjectName(u"lbl_estado_muestreo")
        self.lbl_estado_muestreo.setFont(font6)

        self.layoutInfoMuestreo.addWidget(self.lbl_estado_muestreo, 1, 1, 1, 1)

        self.lbl_db = QLabel(self.page_muestreo)
        self.lbl_db.setObjectName(u"lbl_db")
        font12 = QFont()
        font12.setFamilies([u"Terminal"])
        font12.setPointSize(9)
        self.lbl_db.setFont(font12)

        self.layoutInfoMuestreo.addWidget(self.lbl_db, 2, 0, 1, 2)


        self.layoutMuestreo.addLayout(self.layoutInfoMuestreo)

        self.layoutPieMuestreo = QHBoxLayout()
        self.layoutPieMuestreo.setSpacing(16)
        self.layoutPieMuestreo.setObjectName(u"layoutPieMuestreo")
        self.btn_muestreoback = QPushButton(self.page_muestreo)
        self.btn_muestreoback.setObjectName(u"btn_muestreoback")
        self.btn_muestreoback.setMinimumSize(QSize(150, 48))
        self.btn_muestreoback.setFont(font1)
        self.btn_muestreoback.setStyleSheet(u"QPushButton { background: #c8c8c8; border: 2px solid #a2a2a2; }QPushButton:hover { background: #b7b7b7; }")

        self.layoutPieMuestreo.addWidget(self.btn_muestreoback)

        self.btn_historial = QPushButton(self.page_muestreo)
        self.btn_historial.setObjectName(u"btn_historial")
        self.btn_historial.setMinimumSize(QSize(0, 48))
        self.btn_historial.setFont(font10)
        self.btn_historial.setStyleSheet(u"QPushButton { background: #bdb5df; border: 2px solid #8a80b5; }QPushButton:hover { background: #a69bce; }")

        self.layoutPieMuestreo.addWidget(self.btn_historial)


        self.layoutMuestreo.addLayout(self.layoutPieMuestreo)


        self.gridLayout_2.addLayout(self.layoutMuestreo, 0, 0, 1, 1)

        self.stackedWidget.addWidget(self.page_muestreo)

        self.layoutPrincipal.addWidget(self.stackedWidget)


        self.gridLayout.addLayout(self.layoutPrincipal, 0, 0, 1, 1)

        MainWindow.setCentralWidget(self.centralwidget)
        self.menubar = QMenuBar(MainWindow)
        self.menubar.setObjectName(u"menubar")
        self.menubar.setGeometry(QRect(0, 0, 800, 22))
        MainWindow.setMenuBar(self.menubar)
        self.statusbar = QStatusBar(MainWindow)
        self.statusbar.setObjectName(u"statusbar")
        MainWindow.setStatusBar(self.statusbar)

        self.retranslateUi(MainWindow)

        self.stackedWidget.setCurrentIndex(0)
        self.cmb_baudios.setCurrentIndex(2)
        self.cmb_periodo.setCurrentIndex(1)


        QMetaObject.connectSlotsByName(MainWindow)
    # setupUi

    def retranslateUi(self, MainWindow):
        MainWindow.setWindowTitle(QCoreApplication.translate("MainWindow", u"HMI RGB - Apilado y paletizado", None))
        self.label_eligeunmodo.setText(QCoreApplication.translate("MainWindow", u"ELIGE UN MODO", None))
        self.img_apilado.setText(QCoreApplication.translate("MainWindow", u"Imagen de apilado", None))
        self.img_paletizado.setText(QCoreApplication.translate("MainWindow", u"Imagen de paletizado", None))
        self.btn_apilar.setText(QCoreApplication.translate("MainWindow", u"APILAR", None))
        self.btn_paletizado.setText(QCoreApplication.translate("MainWindow", u"PALETIZAR", None))
        self.btn_administrar.setText(QCoreApplication.translate("MainWindow", u"ADMINISTRAR", None))
        self.lbl_conexion_inicio.setText(QCoreApplication.translate("MainWindow", u"ESP32: desconectada", None))
        self.label_eligisteapilar.setText(QCoreApplication.translate("MainWindow", u"ELEGISTE APILAR", None))
        self.btn_apilarazul.setText(QCoreApplication.translate("MainWindow", u"AZUL", None))
        self.btn_apilarverde.setText(QCoreApplication.translate("MainWindow", u"VERDE", None))
        self.btn_apilarrojo.setText(QCoreApplication.translate("MainWindow", u"ROJO", None))
        self.btn_apilarback.setText(QCoreApplication.translate("MainWindow", u"BACK", None))
        self.btn_apilaraceptar.setText(QCoreApplication.translate("MainWindow", u"ACEPTAR", None))
        self.label_eligistepaletizar.setText(QCoreApplication.translate("MainWindow", u"ELEGISTE PALETIZAR", None))
        self.btn_paletizarazul.setText(QCoreApplication.translate("MainWindow", u"AZUL", None))
        self.btn_paletizarverde.setText(QCoreApplication.translate("MainWindow", u"VERDE", None))
        self.btn_paletizarrojo.setText(QCoreApplication.translate("MainWindow", u"ROJO", None))
        self.bt_paletizarback.setText(QCoreApplication.translate("MainWindow", u"BACK", None))
        self.btn_paletizaraceptar.setText(QCoreApplication.translate("MainWindow", u"ACEPTAR", None))
        self.label_tueleccionestaenproceso.setText(QCoreApplication.translate("MainWindow", u"TU ELECCION ESTA EN PROCESO", None))
        self.lbl_modo_proceso.setText(QCoreApplication.translate("MainWindow", u"Modo: -", None))
        self.lbl_paso.setText(QCoreApplication.translate("MainWindow", u"Cubo 0 de 0", None))
        self.lbl_fase.setText(QCoreApplication.translate("MainWindow", u"En espera", None))
        self.lbl_bomba.setText(QCoreApplication.translate("MainWindow", u"Bomba: -", None))
        self.progressBar.setFormat(QCoreApplication.translate("MainWindow", u"%p %", None))
        self.label_mnsjaviso1.setText(QCoreApplication.translate("MainWindow", u"Da clic en STOP si quieres detener el proceso", None))
        self.label_mnsjaviso2.setText(QCoreApplication.translate("MainWindow", u"y regresar al menu principal.", None))
        self.btn_stop.setText(QCoreApplication.translate("MainWindow", u"STOP", None))
        self.label_administrar.setText(QCoreApplication.translate("MainWindow", u"ADMINISTRAR", None))
        self.grupo_com.setTitle(QCoreApplication.translate("MainWindow", u"Puerto COM de la ESP32", None))
        self.lbl_t_puerto.setText(QCoreApplication.translate("MainWindow", u"Puerto:", None))
#if QT_CONFIG(tooltip)
        self.btn_refrescar.setToolTip(QCoreApplication.translate("MainWindow", u"Actualizar lista de puertos", None))
#endif // QT_CONFIG(tooltip)
        self.btn_refrescar.setText(QCoreApplication.translate("MainWindow", u"\u27f3", None))
        self.lbl_t_baudios.setText(QCoreApplication.translate("MainWindow", u"Velocidad:", None))
        self.cmb_baudios.setItemText(0, QCoreApplication.translate("MainWindow", u"9600", None))
        self.cmb_baudios.setItemText(1, QCoreApplication.translate("MainWindow", u"57600", None))
        self.cmb_baudios.setItemText(2, QCoreApplication.translate("MainWindow", u"115200", None))

        self.lbl_t_estado.setText(QCoreApplication.translate("MainWindow", u"Estado:", None))
        self.lbl_conexion.setText(QCoreApplication.translate("MainWindow", u"Desconectado", None))
        self.btn_conectar.setText(QCoreApplication.translate("MainWindow", u"CONECTAR", None))
        self.lbl_nota_admin.setText(QCoreApplication.translate("MainWindow", u"Conecta la ESP32 por USB, actualiza la lista de puertos y pulsa CONECTAR. Cierra el Monitor Serie de Arduino antes de conectar.", None))
        self.btn_muestreo.setText(QCoreApplication.translate("MainWindow", u"MUESTREO DE SUCCION", None))
        self.btn_adminback.setText(QCoreApplication.translate("MainWindow", u"BACK", None))
        self.label_muestreo.setText(QCoreApplication.translate("MainWindow", u"MUESTREO DE SUCCION", None))
        self.lbl_t_periodo.setText(QCoreApplication.translate("MainWindow", u"Periodo:", None))
        self.cmb_periodo.setItemText(0, QCoreApplication.translate("MainWindow", u"100 ms", None))
        self.cmb_periodo.setItemText(1, QCoreApplication.translate("MainWindow", u"200 ms", None))
        self.cmb_periodo.setItemText(2, QCoreApplication.translate("MainWindow", u"500 ms", None))
        self.cmb_periodo.setItemText(3, QCoreApplication.translate("MainWindow", u"1000 ms", None))

        self.btn_iniciar_muestreo.setText(QCoreApplication.translate("MainWindow", u"INICIAR MUESTREO", None))
        self.btn_limpiar_muestreo.setText(QCoreApplication.translate("MainWindow", u"LIMPIAR", None))
        self.btn_suction_muestreo.setText(QCoreApplication.translate("MainWindow", u"SUCTION", None))
        self.btn_stop_muestreo.setText(QCoreApplication.translate("MainWindow", u"STOP", None))
        self.lbl_muestras.setText(QCoreApplication.translate("MainWindow", u"Muestras: 0", None))
        self.lbl_tiempo_succion.setText(QCoreApplication.translate("MainWindow", u"Tiempo succionando: 0.0 s", None))
        self.lbl_ciclos.setText(QCoreApplication.translate("MainWindow", u"Ciclos de succion: 0", None))
        self.lbl_estado_muestreo.setText(QCoreApplication.translate("MainWindow", u"Muestreo detenido", None))
        self.lbl_db.setText(QCoreApplication.translate("MainWindow", u"Base de datos: muestreo_succion.db", None))
        self.btn_muestreoback.setText(QCoreApplication.translate("MainWindow", u"BACK", None))
        self.btn_historial.setText(QCoreApplication.translate("MainWindow", u"VER ULTIMA SESION", None))
    # retranslateUi

