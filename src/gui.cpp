#include "world.hpp"
#include "ambient.hpp"
#include "camera.hpp"
#include "traffic.hpp"
#include "sign_mesh.hpp"
#include "render_batch.hpp"
#include <QSpinBox>
#include <QHBoxLayout>
#include <QCommandLineParser>
#include <QCommandLineOption>
#include <QDebug>
#include "training.hpp"
#include <optional>
#include <QComboBox>
#include <QDateTime>
#include <QStandardPaths>
#include <QDir>
#include <QSaveFile>
#include <QFile>
#include <QFileDialog>
#include <QCoreApplication>
#include <QTableWidget>
#include <QHeaderView>
#include <QVBoxLayout>
#include <QPlainTextEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QLabel>
#include <QPixmap>
#include <QIcon>
#include <QPolygonF>
#include <sstream>
#include <stdexcept>
#include <QDialog>
#include <QFormLayout>
#include <QDoubleSpinBox>
#include <QCheckBox>
#include <QDialogButtonBox>
#include <QOpenGLContext>
#include <QColor>
#include <QRect>
#include <QFont>
#include <QStringList>
#include <QPen>
#include <numbers>
#include "wheel.hpp"
#include "wheel_linux.hpp"
#include "wheel_windows.hpp"
#include <QSettings>
#include <QInputDialog>
#include <QLineEdit>
#include <QFocusEvent>
#include <QApplication>
#include <QOpenGLWidget>
#include <QOpenGLExtraFunctions>
#include <QOpenGLShaderProgram>
#include <QMatrix4x4>
#include <QSurfaceFormat>
#include <QElapsedTimer>
#include <QTimer>
#include <QKeyEvent>
#include <QPainter>
#include <QSet>
#include <cmath>
#include <algorithm>
#include <memory>
#include <vector>
class View final : public QOpenGLWidget, protected QOpenGLExtraFunctions {
    drive::Vehicle car; drive::World world=drive::traffic::cityWorld(); bool contact=false; QSet<int> keys; QTimer timer; QElapsedTimer clock;
    std::unique_ptr<drive::WheelDevice> wheel; drive::WheelProfile profile; bool wheelMode=false; bool focused=true; drive::WheelGate wheelGate; bool wheelReady=false;
    static drive::traffic::Catalog loadPdd(QString& warning){
        auto parse=[](const QString& path){
            QFile file(path);
            if(!file.open(QIODevice::ReadOnly)||file.size()>1024*1024)throw std::runtime_error("catalog read error");
            auto bytes=file.readAll();std::istringstream in(std::string(bytes.constData(),std::size_t(bytes.size())));
            return drive::traffic::loadCatalog(in);
        };
        const auto path=QCoreApplication::applicationDirPath()+"/pdd.tsv";
        if(QFile::exists(path)){try{return parse(path);}catch(const std::exception&){warning=QStringLiteral("Ошибка pdd.tsv: используется встроенный каталог");}}
        return parse(":/data/pdd.tsv");
    }
    bool city=true;
    drive::ambient::Traffic ambient;
    QString catalogWarning;
    drive::traffic::Monitor rules{loadPdd(catalogWarning)};
    std::optional<drive::training::Session> lesson;
    std::vector<drive::training::Record> history;
    QString historyPath,historyWarning;bool historyWritable=true,lessonRecorded=false;
    bool examRunning() const {return lesson&&lesson->running()&&lesson->record().mode==drive::training::Mode::Exam;}
    void loadHistory(){
        historyPath=QStandardPaths::writableLocation(QStandardPaths::AppDataLocation);
        if(historyPath.isEmpty()){historyWritable=false;historyWarning=QStringLiteral("Нет каталога для сохранения истории");return;}
        historyPath+="/training-history.tsv";
        QFile file(historyPath);if(!file.exists())return;
        try{
            if(!file.open(QIODevice::ReadOnly)||file.size()>512*1024)throw std::runtime_error("history read error");
            auto bytes=file.readAll();std::istringstream in(std::string(bytes.constData(),std::size_t(bytes.size())));
            history=drive::training::readHistory(in);
        }catch(const std::exception&){historyWritable=false;historyWarning=QStringLiteral("История повреждена: исходный файл не будет перезаписан");}
    }
    void persistHistory(){
        if(!historyWritable)return;
        try{
            const auto dir=QStandardPaths::writableLocation(QStandardPaths::AppDataLocation);
            if(dir.isEmpty()||!QDir().mkpath(dir))throw std::runtime_error("history directory");
            std::ostringstream out;drive::training::writeHistory(out,history);const auto bytes=out.str();
            QSaveFile file(historyPath);file.setDirectWriteFallback(false);
            if(!file.open(QIODevice::WriteOnly)||file.write(bytes.data(),qint64(bytes.size()))!=qint64(bytes.size())||!file.commit())throw std::runtime_error("history save");
            historyWarning.clear();
        }catch(const std::exception&){historyWarning=QStringLiteral("Не удалось сохранить историю; результаты пока в памяти");}
    }
    void recordLesson(){
        if(!lesson||lesson->running()||lessonRecorded)return;
        auto entry=lesson->record();entry.timestamp=QDateTime::currentSecsSinceEpoch();
        try{drive::training::appendHistory(history,entry);lessonRecorded=true;persistHistory();}
        catch(const std::exception&){lessonRecorded=true;historyWarning=QStringLiteral("Не удалось добавить результат в историю");}
    }
    void endLesson(){if(lesson){lesson->abort();recordLesson();}}
    void refreshGeometry(){if(ready){makeCurrent();uploadGeometry();doneCurrent();}update();}
    void startLesson(drive::training::Exercise exercise,drive::training::Mode mode){
        endLesson();lesson.emplace(exercise,mode);lessonRecorded=false;
        city=lesson->plan().city;world=drive::training::exerciseWorld(exercise);
        outside=false;camera.headYaw=0;camera.headPitch=-3;resetScenario();refreshGeometry();
    }
    void restartScenario(){
        if(lesson){auto exercise=lesson->record().exercise;auto mode=lesson->record().mode;startLesson(exercise,mode);}
        else resetScenario();
    }
    void chooseLesson(){
        if(examRunning()){
            if(QMessageBox::question(this,QStringLiteral("Экзамен"),QStringLiteral("Прервать текущую попытку и открыть выбор упражнений?"))!=QMessageBox::Yes)return;
            endLesson();
        }
        QDialog dialog(this);dialog.setWindowTitle(QStringLiteral("Учебные упражнения"));dialog.resize(570,300);
        QVBoxLayout outer(&dialog);auto* form=new QFormLayout;outer.addLayout(form);
        QComboBox choice(&dialog),mode(&dialog);
        const auto& defs=drive::training::definitions();
        for(const auto& d:defs)choice.addItem(QString::fromUtf8(d.title));
        if(lesson)for(int i=0;i<int(defs.size());++i)if(defs[std::size_t(i)].exercise==lesson->record().exercise)choice.setCurrentIndex(i);
        mode.addItem(QStringLiteral("Обучение — с подсказками"));mode.addItem(QStringLiteral("Экзамен — без подсказок"));
        if(lesson)mode.setCurrentIndex(int(lesson->record().mode));
        form->addRow(QStringLiteral("Упражнение"),&choice);form->addRow(QStringLiteral("Режим"),&mode);
        QLabel instructions(&dialog);instructions.setWordWrap(true);outer.addWidget(&instructions);
        auto updateText=[&](int index){
            const auto& d=defs[std::size_t(index)];
            instructions.setText(QString::fromUtf8(d.instructions)+QStringLiteral("\n\nВремя: %1 с. Зачёт: цель, не менее 70 баллов, без контактов и нарушений. Это учебная оценка, не экзамен ГИБДД.").arg(d.maxSeconds,0,'f',0));
        };
        updateText(choice.currentIndex());connect(&choice,qOverload<int>(&QComboBox::currentIndexChanged),&dialog,updateText);
        QDialogButtonBox buttons(QDialogButtonBox::Ok|QDialogButtonBox::Cancel,&dialog);outer.addWidget(&buttons);
        buttons.button(QDialogButtonBox::Ok)->setText(QStringLiteral("Начать"));connect(&buttons,&QDialogButtonBox::accepted,&dialog,&QDialog::accept);connect(&buttons,&QDialogButtonBox::rejected,&dialog,&QDialog::reject);
        if(dialog.exec()==QDialog::Accepted)startLesson(defs[std::size_t(choice.currentIndex())].exercise,static_cast<drive::training::Mode>(mode.currentIndex()));
    }
    void showHistory(){
        QDialog dialog(this);dialog.setWindowTitle(QStringLiteral("История упражнений"));dialog.resize(1100,530);
        QVBoxLayout layout(&dialog);
        QLabel summary(QStringLiteral("Последние %1 попыток (хранится до 500). Баллы отражают качество, зачёт зависит также от цели.").arg(qulonglong(history.size())),&dialog);
        summary.setWordWrap(true);layout.addWidget(&summary);
        if(!historyWarning.isEmpty()){auto* warning=new QLabel(historyWarning,&dialog);warning->setWordWrap(true);layout.addWidget(warning);}
        QTableWidget table(int(history.size()),12,&dialog);
        table.setHorizontalHeaderLabels({QStringLiteral("Дата"),QStringLiteral("Упражнение"),QStringLiteral("Режим"),QStringLiteral("Результат"),QStringLiteral("Балл"),QStringLiteral("Время, с"),QStringLiteral("Контакты"),QStringLiteral("ПДД"),QStringLiteral("Резкость"),QStringLiteral("Цель, м"),QStringLiteral("Угол, °"),QStringLiteral("Причина")});
        table.setEditTriggers(QAbstractItemView::NoEditTriggers);table.setSelectionBehavior(QAbstractItemView::SelectRows);
        table.horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);table.horizontalHeader()->setStretchLastSection(true);
        for(int i=0;i<table.rowCount();++i){
            const auto& r=history[history.size()-1-std::size_t(i)];const auto& m=r.metrics;
            QStringList cols{QDateTime::fromSecsSinceEpoch(r.timestamp).toLocalTime().toString("dd.MM.yyyy HH:mm:ss"),QString::fromUtf8(drive::training::definition(r.exercise).title),
                QString::fromUtf8(drive::training::modeName(r.mode)),QString::fromUtf8(drive::training::outcomeName(r.outcome)),QString::number(r.score),QString::number(m.elapsed,'f',1),
                QString::number(m.contacts),QString::number(qulonglong(m.violations)),QString::number(m.harsh),QString::number(m.finalDistance,'f',2),QString::number(m.finalAngle*180/std::numbers::pi,'f',1),QString::fromUtf8(drive::training::finishName(r.finish))};
            for(int j=0;j<cols.size();++j)table.setItem(i,j,new QTableWidgetItem(cols[j]));
        }
        layout.addWidget(&table);
        QLabel path(historyPath,&dialog);path.setWordWrap(true);path.setTextInteractionFlags(Qt::TextSelectableByMouse);layout.addWidget(&path);
        QDialogButtonBox close(QDialogButtonBox::Close,&dialog);layout.addWidget(&close);connect(&close,&QDialogButtonBox::rejected,&dialog,&QDialog::reject);dialog.exec();
    }
    static QString utf8(const std::string& value){return QString::fromUtf8(value.data(),qsizetype(value.size()));}
    void resetScenario(){
        if(lesson){const auto& s=lesson->plan().start;car.resetAt(s.x,s.z,s.yaw);}
        else if(city){const auto s=drive::traffic::citySpawn();car.resetAt(s.x,s.z,s.yaw);}else car.reset();
        rules.reset();ambient.reset(lesson?drive::training::trafficScenario(lesson->record().exercise):drive::ambient::Scenario::Free);accumulator=0;contact=false;gear=1;signal=0;keys.clear();wheelGate.disarm();
    }
    void showCatalog(){
        QDialog dialog(this);dialog.setWindowTitle(QStringLiteral("Учебный каталог дорожных знаков"));dialog.resize(900,540);
        QVBoxLayout layout(&dialog);
        QLabel title(QStringLiteral("Начальный каталог. Проверено: %1. Изображения схематические.").arg(utf8(rules.catalog().checked)),&dialog);
        title.setWordWrap(true);layout.addWidget(&title);
        QTableWidget table(int(rules.catalog().entries.size()),4,&dialog);
        table.setHorizontalHeaderLabels({QStringLiteral("Знак"),QStringLiteral("Номер и название"),QStringLiteral("Пункт"),QStringLiteral("Пояснение")});
        table.setEditTriggers(QAbstractItemView::NoEditTriggers);table.setWordWrap(true);
        table.horizontalHeader()->setSectionResizeMode(0,QHeaderView::ResizeToContents);
        table.horizontalHeader()->setSectionResizeMode(1,QHeaderView::ResizeToContents);
        table.horizontalHeader()->setSectionResizeMode(2,QHeaderView::ResizeToContents);
        table.horizontalHeader()->setSectionResizeMode(3,QHeaderView::Stretch);
        table.setIconSize(QSize(72,72));
        for(int row=0;row<table.rowCount();++row){
            const auto& e=rules.catalog().entries[std::size_t(row)];
            QPixmap icon(80,80);icon.fill(Qt::transparent);
            QPainter p(&icon);p.setRenderHint(QPainter::Antialiasing);p.setPen(Qt::NoPen);
            auto mesh=drive::traffic::signMesh(e.glyph,rules.catalog().zoneLimit);
            for(std::size_t j=0;j+2<mesh.size();j+=3){
                QPolygonF triangle;for(std::size_t k=0;k<3;++k)triangle<<QPointF(40+mesh[j+k].x*70,40-mesh[j+k].y*70);
                p.setBrush(QColor::fromRgbF(mesh[j].r,mesh[j].g,mesh[j].b));p.drawPolygon(triangle);
            }
            p.end();
            auto* item=new QTableWidgetItem;item->setIcon(QIcon(icon));table.setItem(row,0,item);
            table.setItem(row,1,new QTableWidgetItem(utf8(e.id)+" — "+utf8(e.title)));
            table.setItem(row,2,new QTableWidgetItem(utf8(e.reference)));
            table.setItem(row,3,new QTableWidgetItem(utf8(e.note)));table.setRowHeight(row,90);
        }
        layout.addWidget(&table);
        QDialogButtonBox close(QDialogButtonBox::Close,&dialog);layout.addWidget(&close);connect(&close,&QDialogButtonBox::rejected,&dialog,&QDialog::reject);dialog.exec();
    }
    QString reportText() const{
        QString report=QStringLiteral("Учебный журнал. Нарушения: %1; события с предупреждениями: %2. Последние до 1000 событий.\n").arg(qulonglong(rules.violations())).arg(qulonglong(rules.total()));
        for(const auto& e:rules.events()){
            report+=QStringLiteral("%1 с | %2 | %3 | %4 км/ч (лимит %5) | x=%6, z=%7 | %8\n")
              .arg(e.time,0,'f',2).arg(drive::traffic::isViolation(e.code)?QStringLiteral("Нарушение"):QStringLiteral("Разбор"))
              .arg(QString::fromUtf8(drive::traffic::description(e.code))).arg(e.speedKmh,0,'f',1).arg(e.limit)
              .arg(e.position.x,0,'f',1).arg(e.position.z,0,'f',1).arg(QString::fromUtf8(drive::traffic::ruleReference(e.code)));
        }
        return report;
    }
    void showReport(){
        QDialog dialog(this);dialog.setWindowTitle(QStringLiteral("Журнал ПДД"));dialog.resize(850,460);
        QVBoxLayout layout(&dialog);QPlainTextEdit report(&dialog);report.setReadOnly(true);report.setPlainText(reportText());layout.addWidget(&report);
        QDialogButtonBox buttons(QDialogButtonBox::Save|QDialogButtonBox::Close,&dialog);layout.addWidget(&buttons);
        connect(&buttons,&QDialogButtonBox::rejected,&dialog,&QDialog::reject);
        connect(buttons.button(QDialogButtonBox::Save),&QPushButton::clicked,&dialog,[&]{
            auto path=QFileDialog::getSaveFileName(&dialog,QStringLiteral("Сохранить журнал"),"pdd-report.txt","Text (*.txt)");
            if(path.isEmpty())return;QFile file(path);auto data=report.toPlainText().toUtf8();
            if(!file.open(QIODevice::WriteOnly)||file.write(data)!=data.size())QMessageBox::warning(&dialog,"DriveStudy3D",QStringLiteral("Не удалось сохранить журнал"));
        });
        dialog.exec();
    }
    std::unique_ptr<drive::WheelDevice> openWheel(const QString& device){
#if defined(Q_OS_LINUX) && !defined(Q_OS_ANDROID)
        if(!device.isEmpty())return std::make_unique<drive::LinuxWheel>(device.toStdString());
#elif defined(Q_OS_WIN)
        bool numeric=false;const auto id=device.toUInt(&numeric);
        if(numeric&&id<joyGetNumDevs())return std::make_unique<drive::WindowsWheel>(id);
#endif
        return {};
    }
    void configureWheel(){
#if !defined(Q_OS_WIN) && !(defined(Q_OS_LINUX) && !defined(Q_OS_ANDROID))
        QMessageBox::information(this,QStringLiteral("Руль"),QStringLiteral("Поддержка руля предусмотрена пока для Windows и Linux."));return;
#endif
        QSettings settings("DriveStudy3D","DriveStudy3D");
        QDialog dialog(this);dialog.setWindowTitle(QStringLiteral("Руль: диагностика и калибровка"));dialog.resize(770,590);
        QVBoxLayout layout(&dialog);auto* form=new QFormLayout;layout.addLayout(form);
        QComboBox devices(&dialog);devices.setEditable(true);
#if defined(Q_OS_LINUX) && !defined(Q_OS_ANDROID)
        const auto saved=settings.value("device","/dev/input/js0").toString();
        const auto entries=QDir("/dev/input").entryList({"js*"},QDir::System|QDir::Files,QDir::Name);
        for(const auto& entry:entries)devices.addItem("/dev/input/"+entry);
#elif defined(Q_OS_WIN)
        const auto saved=settings.value("device","0").toString();
        for(UINT id=0;id<joyGetNumDevs();++id){
            JOYCAPSW caps{};JOYINFOEX pos{};pos.dwSize=sizeof(pos);pos.dwFlags=JOY_RETURNALL;
            if(joyGetDevCapsW(id,&caps,sizeof caps)==JOYERR_NOERROR&&joyGetPosEx(id,&pos)==JOYERR_NOERROR)
                devices.addItem(QString::number(id),QString::fromWCharArray(caps.szPname));
        }
#else
        const QString saved;
#endif
        devices.setEditText(saved);form->addRow(QStringLiteral("Устройство (путь или номер)"),&devices);
        QLabel status(&dialog);status.setWordWrap(true);layout.addWidget(&status);
        QTableWidget raw(4,8,&dialog);raw.horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
        raw.verticalHeader()->hide();raw.horizontalHeader()->hide();raw.setEditTriggers(QAbstractItemView::NoEditTriggers);
        raw.setFocusPolicy(Qt::NoFocus);raw.setFixedHeight(132);
        for(int i=0;i<32;++i){raw.setItem(i/8,i%8,new QTableWidgetItem);raw.setRowHeight(i/8,31);}
        layout.addWidget(&raw);
        QLabel instructions(QStringLiteral("Поворачивайте руль и нажимайте педали, наблюдая номера осей. Укажите диапазоны и инверсию. Для общей оси педалей используйте один номер и противоположную инверсию."),&dialog);
        instructions.setWordWrap(true);layout.addWidget(&instructions);
        struct Controls{QSpinBox* index;QDoubleSpinBox *low,*center,*high;QCheckBox* invert;};
        auto axisRow=[&](QString key,QString caption,drive::Axis defaults){
            auto* row=new QWidget(&dialog);auto* h=new QHBoxLayout(row);h->setContentsMargins(0,0,0,0);
            Controls c; c.index=new QSpinBox(row);c.index->setRange(0,31);c.index->setValue(settings.value(key+"/index",defaults.index).toInt());h->addWidget(c.index);
            auto field=[&](const QString& part,double val){auto* f=new QDoubleSpinBox(row);f->setDecimals(3);f->setRange(-1,1);f->setSingleStep(.01);f->setValue(settings.value(key+"/"+part,val).toDouble());h->addWidget(f);return f;};
            c.low=field("low",defaults.low);c.center=field("center",defaults.center);c.high=field("high",defaults.high);
            c.invert=new QCheckBox(QStringLiteral("Инверсия"),row);c.invert->setChecked(settings.value(key+"/invert",defaults.invert).toBool());h->addWidget(c.invert);
            form->addRow(caption,row);return c;
        };
        drive::WheelProfile defaults;
        form->addRow(QStringLiteral("Калибровка"),new QLabel(QStringLiteral("Ось | минимум | центр | максимум | инверсия"),&dialog));
        auto steer=axisRow("steer",QStringLiteral("Руль"),defaults.steer),gas=axisRow("gas",QStringLiteral("Газ"),defaults.gas),brake=axisRow("brake",QStringLiteral("Тормоз"),defaults.brake);
        QCheckBox combined(QStringLiteral("Объединённая ось педалей"),&dialog);combined.setChecked(settings.value("combined",false).toBool());form->addRow(&combined);
        QDoubleSpinBox deadzone(&dialog),sensitivity(&dialog);
        deadzone.setDecimals(3);deadzone.setRange(0,.5);deadzone.setValue(settings.value("deadzone",.04).toDouble());form->addRow(QStringLiteral("Мёртвая зона"),&deadzone);
        sensitivity.setDecimals(2);sensitivity.setRange(.2,5);sensitivity.setValue(settings.value("sensitivity",1).toDouble());form->addRow(QStringLiteral("Чувствительность"),&sensitivity);
        QLabel preview(&dialog);preview.setWordWrap(true);layout.addWidget(&preview);
        QDialogButtonBox buttons(QDialogButtonBox::Ok|QDialogButtonBox::Cancel,&dialog);layout.addWidget(&buttons);
        auto* accept=buttons.button(QDialogButtonBox::Ok);accept->setText(QStringLiteral("Применить"));
        auto readAxis=[](Controls c){return drive::Axis{c.index->value(),c.low->value(),c.center->value(),c.high->value(),c.invert->isChecked()};};
        auto readProfile=[&]{drive::WheelProfile p;p.steer=readAxis(steer);p.gas=readAxis(gas);p.brake=readAxis(brake);p.deadzone=deadzone.value();p.sensitivity=sensitivity.value();p.combined=combined.isChecked();return p;};
        QString selected;std::unique_ptr<drive::WheelDevice> probe;
        drive::WheelSample sample;QTimer probeTimer(&dialog);
        auto scan=[&]{
            const auto device=devices.currentText().trimmed();
            if(device!=selected||!probe){selected=device;probe=openWheel(device);}
            sample=probe?probe->poll():drive::WheelSample{};
            const auto name=probe?utf8(probe->name()):QString();
            status.setText(sample.connected?QStringLiteral("Подключено: %1 %2").arg(device,name):QStringLiteral("Нет сигнала: проверьте подключение, номер и права доступа"));
            for(int i=0;i<32;++i)raw.item(i/8,i%8)->setText(sample.valid[i]?QStringLiteral("%1: %2").arg(i).arg(sample.axes[i],0,'f',3):QStringLiteral("%1: —").arg(i));
            const auto next=readProfile();const auto u=drive::wheelInput(sample,next,1);
            const bool valid=drive::wheelReady(sample,next);
            preview.setText(!drive::validProfile(next)?QStringLiteral("Неверная калибровка или конфликт осей"):!valid?QStringLiteral("Обязательные оси не обнаружены"):QStringLiteral("Руль %1 | газ %2% | тормоз %3%").arg(u.steer,0,'f',2).arg(u.throttle*100,0,'f',0).arg(u.brake*100,0,'f',0));
            accept->setEnabled(valid);
        };
        connect(&probeTimer,&QTimer::timeout,&dialog,scan);probeTimer.start(50);scan();
        connect(&buttons,&QDialogButtonBox::accepted,&dialog,[&]{scan();if(accept->isEnabled())dialog.accept();});
        connect(&buttons,&QDialogButtonBox::rejected,&dialog,&QDialog::reject);
        if(dialog.exec()!=QDialog::Accepted)return;
        const auto next=readProfile();if(!probe||!drive::wheelReady(probe->poll(),next))return;
        wheel=std::move(probe);profile=next;wheelMode=true;wheelGate.disarm();
        settings.setValue("device",selected);settings.setValue("deadzone",next.deadzone);settings.setValue("sensitivity",next.sensitivity);settings.setValue("combined",next.combined);
        auto save=[&](QString n,drive::Axis a){settings.setValue(n+"/index",a.index);settings.setValue(n+"/low",a.low);settings.setValue(n+"/center",a.center);settings.setValue(n+"/high",a.high);settings.setValue(n+"/invert",a.invert);};save("steer",next.steer);save("gas",next.gas);save("brake",next.brake);
    }
    double accumulator=0;
    bool outside=false, ready=false, configuring=false;
    int gear=1, signal=0; // -1 left, 1 right, 2 hazard
    double signalTime=0, steering=0;
    drive::ViewSettings camera;
    GLuint vao=0,vbo=0;
    int staticCount=0, discStart=0, discCount=0, vpLocation=-1, instanceLocation=-1;
    using Group=drive::render::Group;
    struct GpuGroup {GLuint vao=0,buffer=0;std::size_t capacity=0;};
    std::array<GpuGroup,static_cast<std::size_t>(Group::Count)> gpuGroups{};
    drive::render::Frame frame;
    Group buildingGroup=Group::WorldBoxes;
    bool diagnostics=false, smokeTest=false;
    int drawCalls=0, cameraPasses=0, smokeFrames=0;
    double renderMs=0,frameMs=0;
    QElapsedTimer frameClock;
    std::unique_ptr<QOpenGLShaderProgram> shader;
    QMatrix4x4 vp;
    QString error;
    std::array<drive::Rect,3> mirrors{};
    static QVector3D glPoint(drive::Vec3 v){return {float(-v.x),float(v.y),float(v.z)};}
    static QVector3D glDirection(drive::Vec3 v){return glPoint(v);}
    void loadCamera(){
        QSettings s("DriveStudy3D","DriveStudy3D");
        s.beginGroup("view");
        camera.eyeHeight=s.value("eyeHeight",camera.eyeHeight).toDouble();
        camera.seatZ=s.value("seatZ",camera.seatZ).toDouble();
        camera.screenWidthCm=s.value("screenWidthCm",camera.screenWidthCm).toDouble();
        camera.distanceCm=s.value("distanceCm",camera.distanceCm).toDouble();
        camera.mirrors=s.value("mirrors",camera.mirrors).toBool();
        for(int i=0;i<3;++i){
            camera.mirrorYaw[i]=s.value(QString("yaw%1").arg(i),camera.mirrorYaw[i]).toDouble();
            camera.mirrorPitch[i]=s.value(QString("pitch%1").arg(i),camera.mirrorPitch[i]).toDouble();
        }
        camera=drive::sanitize(camera);
    }
    void saveCamera(){
        QSettings s("DriveStudy3D","DriveStudy3D");
        s.beginGroup("view");
        s.setValue("eyeHeight",camera.eyeHeight);s.setValue("seatZ",camera.seatZ);
        s.setValue("screenWidthCm",camera.screenWidthCm);s.setValue("distanceCm",camera.distanceCm);
        s.setValue("mirrors",camera.mirrors);
        for(int i=0;i<3;++i){s.setValue(QString("yaw%1").arg(i),camera.mirrorYaw[i]);s.setValue(QString("pitch%1").arg(i),camera.mirrorPitch[i]);}
    }
    void configureView(){
        QDialog dialog(this);dialog.setWindowTitle(QStringLiteral("Посадка и зеркала"));
        QFormLayout form(&dialog);
        auto number=[&](const QString& label,double value,double lo,double hi,double step,int decimals){
            auto* n=new QDoubleSpinBox(&dialog);n->setDecimals(decimals);n->setRange(lo,hi);n->setSingleStep(step);n->setValue(value);form.addRow(label,n);return n;
        };
        auto* eye=number("Высота глаз, м",camera.eyeHeight,1.08,1.36,.01,2);
        auto* seat=number("Положение от задней оси, м",camera.seatZ,.78,1.38,.01,2);
        auto* screen=number("Ширина видимой области монитора, см",camera.screenWidthCm,25,200,1,1);
        auto* dist=number("Расстояние от глаз до монитора, см",camera.distanceCm,25,200,1,1);
        std::array<QDoubleSpinBox*,3> yaw{},pitch{};
        const QStringList names{QStringLiteral("Левое"),QStringLiteral("Салонное"),QStringLiteral("Правое")};
        for(int i=0;i<3;++i){
            yaw[i]=number(names[i]+(i==1?" — поворот, °":" — угол наружу, °"),camera.mirrorYaw[i],i==1?-25:0,i==1?25:45,1,1);
            pitch[i]=number(names[i]+" — наклон, °",camera.mirrorPitch[i],-30,15,1,1);
        }
        QCheckBox show(QStringLiteral("Показывать зеркала"),&dialog);show.setChecked(camera.mirrors);form.addRow(&show);
        QDialogButtonBox buttons(QDialogButtonBox::Ok|QDialogButtonBox::Cancel,&dialog);
        form.addRow(&buttons);connect(&buttons,&QDialogButtonBox::accepted,&dialog,&QDialog::accept);
        connect(&buttons,&QDialogButtonBox::rejected,&dialog,&QDialog::reject);
        if(dialog.exec()==QDialog::Accepted){
            camera.eyeHeight=eye->value();camera.seatZ=seat->value();camera.screenWidthCm=screen->value();camera.distanceCm=dist->value();camera.mirrors=show.isChecked();
            for(int i=0;i<3;++i){camera.mirrorYaw[i]=yaw[i]->value();camera.mirrorPitch[i]=pitch[i]->value();}
            camera=drive::sanitize(camera);saveCamera();
        }
    }
    void tick(){
        const double elapsed=std::clamp(clock.nsecsElapsed()*1e-9,0.,.1);clock.restart();accumulator+=elapsed;
        drive::Input u;
        u.throttle=keys.contains(Qt::Key_W);u.brake=keys.contains(Qt::Key_S);
        u.steer=int(keys.contains(Qt::Key_D))-int(keys.contains(Qt::Key_A));
        u.gear=gear;u.handbrake=keys.contains(Qt::Key_Space);
        if(wheelMode&&wheel){
            auto sample=wheel->poll();
            wheelReady=drive::wheelReady(sample,profile);
            u=wheelGate.apply(sample,profile,gear,focused&&!configuring);
            u.handbrake=keys.contains(Qt::Key_Space);
            if(keys.contains(Qt::Key_S)){u.throttle=0;u.brake=1;}
        }
        if(!focused||configuring){u.throttle=0;u.brake=1;u.steer=0;}
        steering=u.steer;
        camera.headYaw+=90*elapsed*(int(keys.contains(Qt::Key_Right))-int(keys.contains(Qt::Key_Left)));
        camera.headPitch+=65*elapsed*(int(keys.contains(Qt::Key_Up))-int(keys.contains(Qt::Key_Down)));
        camera=drive::sanitize(camera);
        signalTime=std::fmod(signalTime+elapsed,0.8);
        while(accumulator>=drive::Vehicle::dt){
            if(!configuring&&(!lesson||(lesson->running()&&focused))){
                auto previous=car.state();
                const bool dynamic=city&&ambient.scenario()!=drive::ambient::Scenario::None;
                contact=dynamic?ambient.step(world,car,u,rules.time()):world.step(car,u);
                if(city)rules.advance(previous,car.state(),drive::Vehicle::dt,dynamic?ambient.evidence():drive::traffic::YieldEvidence{});
                if(lesson){
                    lesson->advance(previous,car.state(),u,contact,city?rules.violations():0,city?rules.total()-rules.violations():0,drive::Vehicle::dt,dynamic?ambient.stage():0);
                    if(!lesson->running()){recordLesson();keys.clear();wheelGate.disarm();}
                }
            }
            accumulator-=drive::Vehicle::dt;
        }
        update();
    }
    static constexpr float corners[8][3]={
        {-.5,-.5,-.5},{.5,-.5,-.5},{.5,.5,-.5},{-.5,.5,-.5},
        {-.5,-.5,.5},{.5,-.5,.5},{.5,.5,.5},{-.5,.5,.5}
    };
    static constexpr int indices[36]={0,1,2,0,2,3,4,6,5,4,7,6,0,4,5,0,5,1,3,2,6,3,6,7,0,3,7,0,7,4,1,5,6,1,6,2};
    static void addBox(std::vector<float>& data,QVector3D pos,QVector3D size,QVector3D color,
                       double startHeight=0,double endHeight=0){
        for(int i:indices){
            const auto& p=corners[i];
            float shade=.86f+.14f*p[1];
            const float yOffset=float(p[2]<0?startHeight:endHeight);
            data.insert(data.end(),{pos.x()+size.x()*p[0],pos.y()+size.y()*p[1]+yOffset,pos.z()+size.z()*p[2],
                                     color.x()*shade,color.y()*shade,color.z()*shade});
        }
    }
    void buildCity(std::vector<float>& data){
        const QVector3D asphalt(.32f,.32f,.32f),white(.98f,.98f,.96f),metal(.32f,.34f,.35f);
        addBox(data,{0,-.15f,0},{240,.2f,240},{.38f,.48f,.35f});
        addBox(data,{0,-.025f,0},{7,.05f,204},asphalt);
        for(float z:{float(drive::traffic::equalJunctionZ),0.f,54.f})addBox(data,{0,-.025f,z},{70,.05f,7},asphalt);
        for(const auto& o:world.objects())addBox(data,{float(-o.x),float(o.height/2),float(o.z)},{float(o.width),float(o.height),float(o.length)},{.65f,.65f,.65f});
        const auto& l=drive::traffic::cityLayout();
        for(const auto& m:l.marks)addBox(data,{float(-m.center.x),.008f,float(m.center.z)},{float(m.width),.011f,float(m.length)},white);
        for(const auto& sign:l.signs){
            auto* entry=rules.catalog().find(sign.id);if(!entry)continue;
            addBox(data,{float(-sign.position.x),1.05f,float(sign.position.z)},{.065f,2.1f,.065f},metal);
            const auto mesh=drive::traffic::signMesh(entry->glyph,rules.catalog().zoneLimit);
            // Back surface in the center plane; front polygons are offset toward the viewer.
            for(std::size_t i=0;i<mesh.size();++i){
                const auto& v=mesh[i];const double u=v.x*.8,zOffset=0.;
                data.insert(data.end(),{float(-(sign.position.x+sign.normal.z*u+sign.normal.x*zOffset)),float(2.25+v.y*.8),float(sign.position.z-sign.normal.x*u+sign.normal.z*zOffset),.34f,.36f,.36f});
            }
            for(std::size_t i=0;i<mesh.size();++i){
                const auto& v=mesh[i];const double u=v.x*.8,zOffset=-.027-double(i/3)*.00002;
                data.insert(data.end(),{float(-(sign.position.x+sign.normal.z*u+sign.normal.x*zOffset)),float(2.25+v.y*.8),float(sign.position.z-sign.normal.x*u+sign.normal.z*zOffset),v.r,v.g,v.b});
            }
        }
        for(const auto& g:l.gates)if(g.signal){
            double x=g.point.x+g.normal.z*2.35,z=g.point.z-g.normal.x*2.35;
            addBox(data,{float(-x),1.35f,float(z)},{.09f,2.7f,.09f},metal);
        }
    }
    void buildWorld(std::vector<float>& data){
        if(city){buildCity(data);return;}
        // Вся неподвижная сцена — один общий неизменяемый буфер.
        addBox(data,{0,-.15f,0},{200,.2f,200},{.38f,.48f,.35f});
        for(auto interval:std::array<std::pair<int,int>,4>{{{-90,45},{45,55},{55,65},{65,90}}}){
            const auto [a,b]=interval;
            addBox(data,{0,-.025f,float(a+b)/2},{20,.05f,float(b-a)},{.32f,.32f,.32f},
                   world.elevation(a),world.elevation(b));
        }
        for(int z=-85;z<90;z+=5)
            addBox(data,{0,.006f,float(z)},{.12f,.012f,2.5f},{.9f,.9f,.9f},world.elevation(z-1.25),world.elevation(z+1.25));
        for(const auto& o:world.objects()){
            // Длинные боковые бордюры повторяют тот же профиль подъёма.
            QVector3D color=o.height<.2?QVector3D(.65f,.65f,.65f):o.height>1.1?QVector3D(.45f,.49f,.52f):QVector3D(.9f,.42f,.10f);
            if(o.length>100){
                for(auto interval:std::array<std::pair<int,int>,4>{{{-90,45},{45,55},{55,65},{65,90}}}){
                    const auto [a,b]=interval;
                    addBox(data,{float(-o.x),float(o.height/2),float(a+b)/2},{float(o.width),float(o.height),float(b-a)},color,world.elevation(a),world.elevation(b));
                }
            }else addBox(data,{float(-o.x),float(o.height/2+world.elevation(o.z)),float(o.z)},{float(o.width),float(o.height),float(o.length)},color);
        }
        if(!lesson)for(int z=9;z<=27;z+=6)
            addBox(data,{-7,.008f,float(z)},{5,.012f,.1f},{.95f,.95f,.95f});
    }
    void box(const QMatrix4x4& parent,QVector3D pos,QVector3D size,QVector3D color,float angle=0,QVector3D axis={0,1,0}){
        QMatrix4x4 model=parent;model.translate(pos);model.rotate(angle,axis);model.scale(size);
        frame.get(buildingGroup).push_back(drive::render::instance(model.constData(),color.x(),color.y(),color.z()));
    }
    void buildGoal(std::vector<float>& data){
        if(!lesson)return;
        const auto& g=lesson->plan().goal;
        // Все имеющиеся площадки ориентированы вдоль осей мира.
        const bool perpendicular=std::abs(std::sin(g.yaw))>.5;
        const double wx=perpendicular?g.length:g.width,wz=perpendicular?g.width:g.length;
        const double a=g.z-wz/2,b=g.z+wz/2;
        const QVector3D white(.99f,.98f,.89f);
        for(double x:{g.x-wx/2,g.x+wx/2}){
            std::vector<double> cuts{a};for(double z:{45.,55.,65.})if(z>a&&z<b)cuts.push_back(z);cuts.push_back(b);
            for(std::size_t i=1;i<cuts.size();++i){
                const double lo=cuts[i-1],hi=cuts[i];
                addBox(data,{float(-x),.028f,float((lo+hi)/2)},{.065f,.014f,float(hi-lo)},white,world.elevation(lo),world.elevation(hi));
            }
        }
        for(double z:{a,b})addBox(data,{float(-g.x),float(world.elevation(z)+.028),float(z)},{float(wx),.014f,.065f},white);
    }
    void uploadGeometry(){
        std::vector<float> vertices;addBox(vertices,{0,0,0},{1,1,1},{1,1,1});buildWorld(vertices);buildGoal(vertices);
        staticCount=int(vertices.size()/6)-36;discStart=int(vertices.size()/6);
        for(int i=0;i<32;++i){
            const float a=float(2*std::numbers::pi*i/32),b=float(2*std::numbers::pi*(i+1)/32);
            vertices.insert(vertices.end(),{0,0,0,1,1,1,std::cos(a),std::sin(a),0,1,1,1,std::cos(b),std::sin(b),0,1,1,1});
        }
        discCount=int(vertices.size()/6)-discStart;
        glBindVertexArray(vao);glBindBuffer(GL_ARRAY_BUFFER,vbo);
        glBufferData(GL_ARRAY_BUFFER,vertices.size()*sizeof(float),vertices.data(),GL_STATIC_DRAW);
        baseAttributes();
        glBindVertexArray(0);
    }
    void baseAttributes(){
        glEnableVertexAttribArray(0);glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,6*sizeof(float),nullptr);
        glEnableVertexAttribArray(1);glVertexAttribPointer(1,3,GL_FLOAT,GL_FALSE,6*sizeof(float),reinterpret_cast<const void*>(3*sizeof(float)));
    }
    void initGroups(){
        using I=drive::render::Instance;
        for(auto& g:gpuGroups){
            glGenVertexArrays(1,&g.vao);glGenBuffers(1,&g.buffer);
            glBindVertexArray(g.vao);glBindBuffer(GL_ARRAY_BUFFER,vbo);baseAttributes();
            glBindBuffer(GL_ARRAY_BUFFER,g.buffer);
            for(unsigned i=0;i<4;++i){
                glEnableVertexAttribArray(2+i);
                glVertexAttribPointer(2+i,4,GL_FLOAT,GL_FALSE,sizeof(I),reinterpret_cast<const void*>(std::size_t(i)*4*sizeof(float)));
                glVertexAttribDivisor(2+i,1);
            }
            glEnableVertexAttribArray(6);
            glVertexAttribPointer(6,3,GL_FLOAT,GL_FALSE,sizeof(I),reinterpret_cast<const void*>(offsetof(I,color)));
            glVertexAttribDivisor(6,1);
        }
        glBindVertexArray(0);glBindBuffer(GL_ARRAY_BUFFER,0);
    }
    void uploadFrame(){
        using I=drive::render::Instance;
        for(std::size_t i=0;i<gpuGroups.size();++i){
            auto& g=gpuGroups[i];const auto& instances=frame.groups[i];
            if(instances.empty())continue;
            const auto bytes=instances.size()*sizeof(I);
            glBindBuffer(GL_ARRAY_BUFFER,g.buffer);
            if(bytes>g.capacity)g.capacity=std::max(bytes,g.capacity*2);
            // Orphaning: не ждать, пока предыдущий кадр закончит читать буфер.
            glBufferData(GL_ARRAY_BUFFER,GLsizeiptr(g.capacity),nullptr,GL_STREAM_DRAW);
            glBufferSubData(GL_ARRAY_BUFFER,0,GLsizeiptr(bytes),instances.data());
        }
        glBindBuffer(GL_ARRAY_BUFFER,0);
    }
    void drawGroup(Group group){
        if(group==Group::Count)return;
        const auto n=frame.get(group).size();if(!n)return;
        glBindVertexArray(gpuGroups[static_cast<std::size_t>(group)].vao);
        glDrawArraysInstanced(GL_TRIANGLES,group==Group::Lenses?discStart:0,
                              group==Group::Lenses?discCount:36,GLsizei(n));
        ++drawCalls;
    }
    void buildLights(){
        if(!city)return;
        using drive::traffic::Light;
        for(const auto& g:drive::traffic::cityLayout().gates)if(g.signal){
            QMatrix4x4 model;
            model.translate(float(-(g.point.x+g.normal.z*2.35)),2.95f,float(g.point.z-g.normal.x*2.35));
            model.rotate(float(std::atan2(-g.normal.x,g.normal.z)*180/std::numbers::pi),0,1,0);
            box(model,{0,0,0},{.35f,.94f,.18f},{.075f,.075f,.08f});
            const auto phase=drive::traffic::lightAt(rules.time(),g.mainAxis);
            for(int i=0;i<3;++i){
                const bool on=i==0?(phase==Light::Red||phase==Light::RedYellow):i==1?(phase==Light::Yellow||phase==Light::RedYellow):phase==Light::Green;
                const QVector3D color=i==0?QVector3D(1,.025f,.015f):i==1?QVector3D(1,.76f,.02f):QVector3D(.04f,1,.13f);
                QMatrix4x4 lens=model;lens.translate(0,.29f-.29f*i,-.10f);lens.scale(.12f,.12f,1.f);
                const auto tint=on?color:color*.12f;
                frame.get(Group::Lenses).push_back(drive::render::instance(lens.constData(),tint.x(),tint.y(),tint.z()));
            }
        }
    }
    void switchScenario(){
        endLesson();lesson.reset();lessonRecorded=false;city=!city;world=city?drive::traffic::cityWorld():drive::trainingWorld();resetScenario();refreshGeometry();
    }
    QMatrix4x4 carTransform(const drive::State& s,double elevation) const {
        QMatrix4x4 m;m.translate(float(-s.x),float(elevation),float(s.z));
        m.rotate(float(-s.yaw*180/std::numbers::pi),0,1,0);m.scale(-1,1,1);return m;
    }
    void carExterior(const QMatrix4x4& m){
        box(m,{0,.64f,1.30f},{1.8f,.62f,4.4f},{.2f,.35f,.65f});
        box(m,{0,1.28f,1.08f},{1.56f,.18f,1.98f},{.23f,.33f,.52f});
        // Геометрическая рама вместо непрозрачного блока остекления.
        for(float x:{-.78f,.78f})for(float z:{.15f,1.92f})
            box(m,{x,1.04f,z},{.08f,.50f,.10f},{.2f,.3f,.48f});
        for(float x:{-.78f,.78f})for(float z:{0.f,2.65f})
            box(m,{x,.32f,z},{.21f,.64f,.64f},{.08f,.08f,.09f},z>2?float(steering*35):0);
        for(float x:{-.82f,.82f}){
            box(m,{x,.69f,3.49f},{.14f,.12f,.025f},{.8f,.8f,.65f});
            box(m,{x,.69f,-.91f},{.14f,.12f,.025f},{.7f,.10f,.08f});
        }
    }
    void cockpit(const QMatrix4x4& m){
        const QVector3D dark(.13f,.15f,.17f),trim(.25f,.28f,.31f);
        box(m,{0,.78f,2.61f},{1.8f,.18f,1.72f},{.24f,.34f,.52f}); // капот
        box(m,{0,.84f,1.86f},{1.72f,.22f,.52f},dark); // панель
        box(m,{-.35f,.99f,1.88f},{.42f,.12f,.15f},trim); // козырёк приборов
        box(m,{0,1.42f,1.25f},{1.69f,.10f,1.58f},dark); // крыша
        box(m,{0,.82f,-.23f},{1.65f,.20f,.30f},trim); // задняя полка
        for(float x:{-.85f,.85f}){
            box(m,{x, .78f,1.0f},{.10f,.34f,2.45f},dark); // двери
            box(m,{x,1.18f,1.93f},{.085f,.58f,.12f},trim,-20,{1,0,0}); // передняя стойка
            box(m,{x,1.18f,.40f},{.09f,.57f,.14f},trim); // средняя стойка
            box(m,{x,1.16f,-.18f},{.10f,.58f,.14f},trim);
            box(m,{x*1.19f,1.08f,1.82f},{.22f,.12f,.17f},dark); // корпуса зеркал
        }
        // Рулевое колесо 36 см, объёмный обод и спицы; поворот по входу.
        QMatrix4x4 wheelMatrix=m;wheelMatrix.translate(-.35f,.99f,1.59f);
        wheelMatrix.rotate(-22,1,0,0);wheelMatrix.rotate(float(-drive::wheelAngle(steering)),0,0,1);
        constexpr int segments=20;
        for(int i=0;i<segments;++i){
            const float a=float(2*std::numbers::pi*i/segments);
            box(wheelMatrix,{.18f*std::cos(a),.18f*std::sin(a),0},{.037f,.064f,.038f},dark,float(a*180/std::numbers::pi),{0,0,1});
        }
        box(wheelMatrix,{0,0,0},{.15f,.065f,.045f},trim);
        box(wheelMatrix,{0,-.085f,0},{.044f,.16f,.04f},trim);
        box(wheelMatrix,{0,0,0},{.085f,.08f,.058f},dark);
    }
    void buildTraffic(){
        if(!city||ambient.scenario()==drive::ambient::Scenario::None)return;
        for(const auto& a:ambient.actors()){
            if(!a.active)continue;
            QMatrix4x4 m;m.translate(float(-a.x),0,float(a.z));m.rotate(float(-a.yaw*180/std::numbers::pi),0,1,0);
            if(a.kind==drive::ambient::Kind::Car){
                const QVector3D color(.56f,.33f,.22f);
                box(m,{0,.64f,0},{1.8f,.62f,4.4f},color);
                box(m,{0,1.08f,-.22f},{1.53f,.45f,2.05f},{.23f,.28f,.31f});
                for(float x:{-.79f,.79f})for(float z:{-1.30f,1.35f})
                    box(m,{x,.32f,z},{.22f,.64f,.64f},{.08f,.08f,.09f});
                for(float x:{-.72f,.72f}){
                    box(m,{x,.66f,2.21f},{.23f,.14f,.025f},{.9f,.86f,.65f});
                    box(m,{x,.65f,-2.21f},{.23f,.14f,.025f},{.85f,.09f,.06f});
                }
            }else{
                box(m,{0,1.13f,0},{.46f,.62f,.28f},{.72f,.60f,.21f});
                box(m,{0,1.59f,0},{.24f,.26f,.24f},{.74f,.58f,.45f});
                for(float x:{-.12f,.12f})box(m,{x,.39f,0},{.18f,.78f,.22f},{.19f,.23f,.31f});
            }
        }
    }
    void render(const drive::Camera& c,bool cabin,bool drawCar,double aspect){
        QMatrix4x4 projection,view;
        projection.perspective(float(c.verticalFov),float(aspect),.05f,500.f);
        // Зеркальное изображение: отражение X в clip-space.
        if(c.reflected)projection(0,0)=-projection(0,0);
        auto eye=glPoint(c.eye);
        view.lookAt(eye,eye+glDirection(c.direction),QVector3D(0,1,0));vp=projection*view;
        ++cameraPasses;
        shader->setUniformValue(vpLocation,vp);shader->setUniformValue(instanceLocation,0);
        glBindVertexArray(vao);glDrawArrays(GL_TRIANGLES,36,staticCount);++drawCalls;
        shader->setUniformValue(instanceLocation,1);
        for(auto g:drive::render::visibleGroups(cabin,drawCar))drawGroup(g);
    }
    void destroyGL(){
        if(!context()||!isValid())return;
        makeCurrent();shader.reset();
        for(auto& g:gpuGroups){
            if(g.buffer)glDeleteBuffers(1,&g.buffer);
            if(g.vao)glDeleteVertexArrays(1,&g.vao);
            g={};
        }
        if(vbo)glDeleteBuffers(1,&vbo);
        if(vao)glDeleteVertexArrays(1,&vao);
        vbo=vao=0;ready=false;doneCurrent();
    }
public:
    explicit View(bool smoke=false):smokeTest(smoke){
        if(!smokeTest){loadHistory();loadCamera();}resetScenario();setFocusPolicy(Qt::StrongFocus);
        clock.start();connect(&timer,&QTimer::timeout,this,[this]{tick();});
        timer.setTimerType(Qt::PreciseTimer);timer.start(8);
    }
    ~View() override {timer.stop();endLesson();if(context()) QObject::disconnect(context(),nullptr,this,nullptr);destroyGL();}
protected:
    void initializeGL() override {
        ready=false;
        initializeOpenGLFunctions();
        const auto fmt=context()->format();
        if((context()->isOpenGLES()&&fmt.majorVersion()<3)||(!context()->isOpenGLES()&&(fmt.majorVersion()<3||(fmt.majorVersion()==3&&fmt.minorVersion()<3)))){
            error=QStringLiteral("Требуется OpenGL 3.3 или OpenGL ES 3.0");return;
        }
        glEnable(GL_DEPTH_TEST);
        QObject::connect(context(),&QOpenGLContext::aboutToBeDestroyed,this,[this]{destroyGL();},Qt::DirectConnection);
        shader=std::make_unique<QOpenGLShaderProgram>();
        const QByteArray prefix=context()->isOpenGLES()?"#version 300 es\nprecision highp float;\n":"#version 330 core\n";
        if(!shader->addShaderFromSourceCode(QOpenGLShader::Vertex,prefix+drive::render::vertexShader)||
           !shader->addShaderFromSourceCode(QOpenGLShader::Fragment,prefix+drive::render::fragmentShader)||!shader->link()){
            error=shader->log();return;
        }
        vpLocation=shader->uniformLocation("vp");instanceLocation=shader->uniformLocation("instanced");
        glGenVertexArrays(1,&vao);glGenBuffers(1,&vbo);uploadGeometry();initGroups();
        if(glGetError()!=GL_NO_ERROR){error=QStringLiteral("Не удалось создать буферы OpenGL");return;}
        ready=true;
    }
    void paintGL() override {
        QElapsedTimer paintClock;paintClock.start();
        if(frameClock.isValid())frameMs=frameMs*.9+frameClock.nsecsElapsed()*1e-6*.1;
        frameClock.start();drawCalls=cameraPasses=0;
        const double dpr=devicePixelRatioF();
        const int w=std::max(1,qRound(width()*dpr)),h=std::max(1,qRound(height()*dpr));
        glDisable(GL_SCISSOR_TEST);glViewport(0,0,w,h);
        glClearColor(.65f,.72f,.78f,1);glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
        mirrors={};
        if(ready){
            const auto s=car.state();const double elevation=world.elevation(s.z),aspect=double(w)/h;
            frame.clear();buildingGroup=Group::WorldBoxes;buildLights();buildTraffic();
            const auto transform=carTransform(s,elevation);
            if(!outside){buildingGroup=Group::Cabin;cockpit(transform);}
            if(outside||camera.mirrors){buildingGroup=Group::Exterior;carExterior(transform);}
            uploadFrame();
            shader->bind();glEnable(GL_DEPTH_TEST);glDisable(GL_CULL_FACE);
            render(outside?drive::chaseCamera(s,elevation,aspect):drive::driverCamera(s,elevation,camera,aspect),!outside,outside,aspect);
            if(!outside&&camera.mirrors){
                mirrors=drive::mirrorLayout(w,h);
                glEnable(GL_SCISSOR_TEST);
                for(unsigned i=0;i<mirrors.size();++i){
                    const auto r=mirrors[i];if(r.w<=0||r.h<=0)continue;
                    glViewport(r.x,h-r.y-r.h,r.w,r.h);glScissor(r.x,h-r.y-r.h,r.w,r.h);
                    glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
                    const double ratio=double(r.w)/r.h;
                    render(drive::mirrorCamera(s,elevation,camera,static_cast<drive::Mirror>(i),ratio),false,i!=1,ratio);
                }
                glDisable(GL_SCISSOR_TEST);glViewport(0,0,w,h);
            }
            glBindVertexArray(0);shader->release();
        }
        const double currentRenderMs=paintClock.nsecsElapsed()*1e-6;
        renderMs=renderMs*.9+currentRenderMs*.1;
        if(smokeTest){
            if(!ready){qCritical()<<error;QCoreApplication::exit(2);return;}
            if(glGetError()!=GL_NO_ERROR){qCritical()<<"GL smoke: driver error";QCoreApplication::exit(3);return;}
            if(drawCalls!=(outside?4:15)||cameraPasses!=(outside?1:4)){qCritical()<<"GL smoke: missing passes"<<drawCalls<<cameraPasses;QCoreApplication::exit(4);return;}
            // Read before QPainter. Detect all-background output, not exact pixel matching.
            std::array<unsigned char,4> a{},b{};bool varied=false;
            glReadPixels(w/10,h*9/10,1,1,GL_RGBA,GL_UNSIGNED_BYTE,a.data());
            for(int ix:{1,3,5,7,9})for(int iy:{1,3,5,7,9}){
                glReadPixels(w*ix/10,h*iy/10,1,1,GL_RGBA,GL_UNSIGNED_BYTE,b.data());varied|=a!=b;
            }
            if(glGetError()!=GL_NO_ERROR||!varied){qCritical()<<"GL smoke: framebuffer check failed";QCoreApplication::exit(5);return;}
            if(++smokeFrames==3){outside=true;update();}
            if(smokeFrames>=6){qInfo()<<"GL SMOKE PASSED"<<context()->format().majorVersion()<<context()->format().minorVersion();QCoreApplication::exit(0);}
        }
        QPainter painter(this);painter.setRenderHint(QPainter::Antialiasing);
        const QStringList labels{QStringLiteral("Левое"),QStringLiteral("Заднее"),QStringLiteral("Правое")};
        for(unsigned i=0;i<mirrors.size();++i){
            auto r=mirrors[i];if(!r.w||!r.h)continue;
            QRectF rect(r.x/dpr,r.y/dpr,r.w/dpr,r.h/dpr);
            painter.setPen(QPen(QColor(26,30,33),4));painter.setBrush(Qt::NoBrush);painter.drawRect(rect);
            painter.fillRect(QRectF(rect.left(),rect.bottom()-18,rect.width(),18),QColor(20,23,26,180));
            painter.setPen(Qt::white);painter.drawText(QRectF(rect.left(),rect.bottom()-18,rect.width(),18),Qt::AlignCenter,labels[int(i)]);
        }
        // Компактный приборный блок — не перекрывает дорогу между зеркалами.
        const int panelW=std::min(286,std::max(1,width()-16));
        QRectF panel((width()-panelW)/2.,std::max(0,height()-91),panelW,82);
        painter.setPen(Qt::NoPen);painter.setBrush(QColor(18,23,27,218));painter.drawRoundedRect(panel,8,8);
        painter.setPen(Qt::white);QFont normal=painter.font(),large=normal;large.setPointSizeF(25);large.setBold(true);painter.setFont(large);
        painter.drawText(panel.adjusted(0,0,0,-32),Qt::AlignCenter,QString::number(std::abs(car.state().speed)*3.6,'f',0));
        painter.setFont(normal);painter.drawText(panel.adjusted(0,43,0,-19),Qt::AlignCenter,QStringLiteral("км/ч   |   %1").arg(gear>0?"D":"R"));
        const bool blink=signalTime<.4;
        painter.setPen((blink&&(signal==-1||signal==2))?QColor(83,231,108):QColor(102,114,119));
        painter.drawText(panel.adjusted(12,8,0,-35),Qt::AlignLeft|Qt::AlignVCenter,QStringLiteral("◀"));
        painter.setPen((blink&&(signal==1||signal==2))?QColor(83,231,108):QColor(102,114,119));
        painter.drawText(panel.adjusted(0,8,-12,-35),Qt::AlignRight|Qt::AlignVCenter,QStringLiteral("▶"));
        painter.setPen(contact&&!examRunning()?QColor(255,191,84):QColor(205,214,220));
        painter.drawText(panel.adjusted(0,63,0,0),Qt::AlignCenter,(contact&&!examRunning())?QStringLiteral("Контакт"):wheelMode?(wheelReady&&wheelGate.armed()?QStringLiteral("Руль"):QStringLiteral("Руль: торможение")):QStringLiteral("Клавиатура"));
        painter.setPen(Qt::white);
        painter.fillRect(8,8,std::max(0,std::min(235,width()-16)),42,QColor(18,23,27,170));
        painter.drawText(14,25,QStringLiteral("F6 — обзор  |  F8 — руль"));
        painter.drawText(14,43,examRunning()?QStringLiteral("F5 — повтор  |  F7 — выход"):QStringLiteral("F4 — упражнения  |  F10 — история"));
        if(lesson){
            using namespace drive::training;
            const auto& r=lesson->record();const auto& d=lesson->plan();const auto& m=r.metrics;
            QRectF status(8,57,std::min(310,std::max(1,width()-16)),lesson->running()?(examRunning()?82:174):196);
            painter.fillRect(status,QColor(18,23,27,215));painter.setPen(Qt::white);
            auto line=[&](int y,const QString& str){painter.drawText(QRectF(status.x()+6,status.y()+y,status.width()-12,22),Qt::AlignLeft|Qt::AlignVCenter,str);};
            line(0,QString::fromUtf8(d.title));line(23,QString::fromUtf8(modeName(r.mode))+QStringLiteral(" | осталось %1 с").arg(std::max(0.,d.maxSeconds-m.elapsed),0,'f',0));
            if(lesson->running()){
                if(examRunning())line(46,QStringLiteral("Выполните поставленную задачу"));
                else{
                    line(46,QStringLiteral("До центра цели: %1 м | угол %2°").arg(goalDistance(d.goal,car.state()),0,'f',1).arg(angleError(d.goal,car.state())*180/std::numbers::pi,0,'f',0));
                    line(69,QStringLiteral("Балл %1 | контакты %2 | ПДД %3").arg(r.score).arg(m.contacts).arg(qulonglong(m.violations)));
                    line(92,QStringLiteral("Удержание цели %1 / 1 с").arg(std::min(1.,m.goalHold),0,'f',1));
                    if(d.exercise==Exercise::Hill)line(115,QStringLiteral("Тормоз: %1 | откат %2 м").arg(m.hillHeld?"OK":"0,8 с").arg(m.rollback,0,'f',2));
                    else if(d.exercise==Exercise::City)line(115,QStringLiteral("Перекрёстки %1/2 | лимит %2").arg(m.routeStage).arg(rules.limit(car.state())));
                    else if(trafficScenario(d.exercise)!=drive::ambient::Scenario::None){
                        line(115,ambient.encounterFailed()?QStringLiteral("Условия уступания не выполнены"):
                            m.routeStage==2?QStringLiteral("Уступание: выполнено"):
                            ambient.readyToProceed()?QStringLiteral("Путь свободен — продолжите"):
                            QStringLiteral("Остановитесь и пропустите"));
                    }
                    else if(d.minimumReverse>0)line(115,QStringLiteral("Задний ход %1 / %2 м").arg(m.reverseDistance,0,'f',1).arg(d.minimumReverse,0,'f',0));
                    else line(115,QStringLiteral("Пиковая скорость %1 км/ч").arg(m.peakSpeed*3.6,0,'f',1));
                    line(138,QStringLiteral("F5 повтор | F7 свободный режим"));
                }
            }else{
                painter.setPen(r.outcome==Outcome::Passed?QColor(100,236,130):QColor(255,196,96));
                line(46,QString::fromUtf8(outcomeName(r.outcome))+QStringLiteral(" | %1 баллов").arg(r.score));
                painter.setPen(Qt::white);line(69,QString::fromUtf8(finishName(r.finish)));
                line(92,QStringLiteral("Контакты %1 | ПДД %2 | резкость %3").arg(m.contacts).arg(qulonglong(m.violations)).arg(m.harsh));
                line(115,QStringLiteral("Цель %1 м | угол %2°").arg(m.finalDistance,0,'f',2).arg(m.finalAngle*180/std::numbers::pi,0,'f',1));
                line(138,QStringLiteral("Условия: %1").arg(lesson->requirementsMet()?QStringLiteral("выполнены"):QStringLiteral("не выполнены")));
                line(161,QStringLiteral("F5 повтор | F4 выбор | F10 история"));
            }
            if(!historyWarning.isEmpty()){painter.setPen(Qt::yellow);painter.drawText(QRectF(8,status.bottom()+2,status.width(),40),Qt::TextWordWrap,historyWarning);}
        }else if(city){
            QRectF status(8,57, std::min(345,std::max(1,width()-16)),112);
            painter.fillRect(status,QColor(18,23,27,185));painter.setPen(Qt::white);
            painter.drawText(status.adjusted(6,3,-6,-85),Qt::AlignLeft|Qt::AlignVCenter,
                QStringLiteral("Город | лимит %1 км/ч | нарушений %2").arg(rules.limit(car.state())).arg(qulonglong(rules.violations())));
            painter.drawText(status.adjusted(6,25,-6,-66),Qt::AlignLeft|Qt::AlignVCenter,QStringLiteral("F2 знаки  |  F3 журнал  |  F7 площадка"));
            const auto& backend=ambient.backend();
            painter.drawText(status.adjusted(6,46,-6,-44),Qt::AlignLeft|Qt::AlignVCenter,
                ambient.pedestrianWarning(car.state())?QStringLiteral("Пешеход на переходе — уступите"):
                QStringLiteral("Столкновения: %1").arg(backend.lastUsed()==drive::batch::Used::Cuda?QStringLiteral("CUDA"):backend.diagnostic().empty()?QStringLiteral("CPU"):QStringLiteral("CPU (резерв CUDA)")));
            if(!rules.events().empty()){
                const auto& e=rules.events().back();
                if(rules.time()-e.time<6){
                    painter.setPen(QColor(255,196,96));
                    painter.drawText(status.adjusted(6,67,-6,-2),Qt::AlignLeft|Qt::TextWordWrap,QString::fromUtf8(drive::traffic::description(e.code)));
                }
            }
            if(!catalogWarning.isEmpty()){painter.setPen(Qt::yellow);painter.drawText(8,190,catalogWarning);}
        }else{
            painter.fillRect(8,57,245,26,QColor(18,23,27,185));painter.drawText(14,75,QStringLiteral("Площадка | F7 — город"));
        }
        if(diagnostics&&!examRunning()&&ready){
            const QRectF info(std::max(8,width()-302),8,294,42);
            painter.fillRect(info,QColor(18,23,27,205));painter.setPen(Qt::white);
            painter.drawText(info.adjusted(6,0,-4,-20),Qt::AlignVCenter,
                QStringLiteral("GL: %1 вызовов / %2 камер").arg(drawCalls).arg(cameraPasses));
            painter.drawText(info.adjusted(6,20,-4,0),Qt::AlignVCenter,
                QStringLiteral("FPS ~%1 | CPU GL %2 мс").arg(frameMs>0?1000/frameMs:0,0,'f',1).arg(renderMs,0,'f',2));
        }
        if(!ready){painter.fillRect(rect(),QColor(15,18,22,230));painter.setPen(Qt::white);painter.drawText(rect().adjusted(16,16,-16,-16),Qt::AlignCenter|Qt::TextWordWrap,QStringLiteral("Ошибка OpenGL:\n")+error);}
    }
    void keyPressEvent(QKeyEvent* e) override {
        if(e->isAutoRepeat())return;
        keys.insert(e->key());
        switch(e->key()){
        case Qt::Key_F2:if(examRunning())break;wheelGate.disarm();configuring=true;keys.clear();showCatalog();configuring=false;break;
        case Qt::Key_F3:if(examRunning())break;wheelGate.disarm();configuring=true;keys.clear();showReport();configuring=false;break;
        case Qt::Key_F4:wheelGate.disarm();configuring=true;keys.clear();chooseLesson();configuring=false;break;
        case Qt::Key_F10:if(examRunning())break;wheelGate.disarm();configuring=true;keys.clear();showHistory();configuring=false;break;
        case Qt::Key_F7:switchScenario();break;
        case Qt::Key_F6:wheelGate.disarm();configuring=true;keys.clear();configureView();configuring=false;break;
        case Qt::Key_F8:wheelGate.disarm();configuring=true;keys.clear();configureWheel();configuring=false;break;
        case Qt::Key_F11:if(!examRunning())diagnostics=!diagnostics;break;
        case Qt::Key_F9:if(std::abs(car.state().speed)<.1){wheelMode=false;wheelGate.disarm();}break;
        case Qt::Key_R:gear=-gear;break;
        case Qt::Key_V:if(!examRunning())outside=!outside;break;
        case Qt::Key_M:camera.mirrors=!camera.mirrors;saveCamera();break;
        case Qt::Key_Home:camera.headYaw=0;camera.headPitch=-3;break;
        case Qt::Key_Z:signal=signal==-1?0:-1;signalTime=0;break;
        case Qt::Key_X:signal=signal==1?0:1;signalTime=0;break;
        case Qt::Key_C:signal=signal==2?0:2;signalTime=0;break;
        case Qt::Key_F5:restartScenario();break;
        default:break;
        }
    }
    void keyReleaseEvent(QKeyEvent* e) override {if(!e->isAutoRepeat())keys.remove(e->key());}
    void focusInEvent(QFocusEvent* e) override {focused=true;QOpenGLWidget::focusInEvent(e);}
    void focusOutEvent(QFocusEvent* e) override {focused=false;wheelGate.disarm();keys.clear();QOpenGLWidget::focusOutEvent(e);}
};
int main(int argc,char** argv){
    QSurfaceFormat f;
#if defined(Q_OS_ANDROID) || defined(Q_OS_IOS)
    f.setRenderableType(QSurfaceFormat::OpenGLES);f.setVersion(3,0);
#else
    f.setRenderableType(QSurfaceFormat::OpenGL);f.setVersion(3,3);f.setProfile(QSurfaceFormat::CoreProfile);
#endif
    f.setDepthBufferSize(24);QSurfaceFormat::setDefaultFormat(f);
    QApplication app(argc,argv);
    QCoreApplication::setOrganizationName("DriveStudy3D");QCoreApplication::setApplicationName("DriveStudy3D");
    QCommandLineParser parser;parser.addHelpOption();parser.addOption(QCommandLineOption(QStringLiteral("gl-smoke-test"),QStringLiteral("Run a short real-context GUI smoke test and exit.")));parser.process(app);
    const bool smoke=parser.isSet("gl-smoke-test");
    if(smoke)QTimer::singleShot(15000,&app,[]{qCritical()<<"GL smoke: timeout";QCoreApplication::exit(6);});
    try{View view(smoke);view.resize(1280,720);view.setWindowTitle("DriveStudy3D 0.9.0");view.show();view.setFocus();return app.exec();}
    catch(const std::exception& e){QMessageBox::critical(nullptr,"DriveStudy3D",QString::fromUtf8(e.what()));return 1;}
}
