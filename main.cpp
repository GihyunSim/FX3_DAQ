/**
 * @file main.cpp
 * @brief Qt 기반 Cypress FX3 DAQ 제어 애플리케이션
 * @version 1.0
 * @date 2025-08-27
 *
 * @copyright Copyright (c) 2025
 *
 * 이 프로그램은 Qt 프레임워크를 사용하여 전문적인 GUI를 제공하는 DAQ 애플리케이션입니다.
 * - USB 통신은 별도의 스레드에서 처리하여 GUI의 반응성을 유지합니다.
 * - 'Capture' 버튼으로 소프트웨어 트리거를 전송합니다.
 * - 수신된 ADC 데이터를 실시간 차트로 시각화합니다.
 *
 * [빌드 방법]
 * 1. Qt 개발 환경 (Qt Creator, qmake, C++ 컴파일러)을 설치합니다.
 * 2. libusb-1.0 개발 라이브러리를 설치합니다.
 * 3. .pro 프로젝트 파일에 다음을 추가합니다:
 * QT += core gui widgets charts
 * LIBS += -lusb-1.0
 * 4. qmake 실행 후 빌드합니다.
 *
 * [참고]
 * 이 파일은 단일 파일로 모든 로직을 포함하고 있지만, 실제 프로젝트에서는
 * 헤더(.h)와 소스(.cpp) 파일로 분리하여 관리하는 것이 좋습니다.
 */

#include <QApplication>
#include <QMainWindow>
#include <QPushButton>
#include <QVBoxLayout>
#include <QWidget>
#include <QMessageBox>
#include <QThread>
#include <QDebug>
#include <QtCharts>
#include <vector>

#include <libusb.h>

 // --- C 코드에서 가져온 상수 정의 ---
#define VENDOR_ID    0x04B4
#define PRODUCT_ID   0x101A
#define BULK_EP_OUT  0x01
#define BULK_EP_IN   0x81
#define DATA_SIZE    4000
#define NUM_SAMPLES  1000
#define ADC_MAX_VAL  1023

// USB 통신 및 데이터 처리를 담당하는 클래스 (QObject 상속)
class DaqController : public QObject {
    Q_OBJECT

public:
    explicit DaqController(QObject* parent = nullptr) : QObject(parent) {}
    ~DaqController() {
        if (dev_handle) {
            libusb_release_interface(dev_handle, 0);
            libusb_close(dev_handle);
        }
        if (libusb_context) {
            libusb_exit(libusb_context);
        }
    }

    // USB 장치 초기화
    bool initDevice() {
        if (libusb_init(&libusb_context) < 0) {
            emit errorOccurred("libusb 초기화 실패");
            return false;
        }

        dev_handle = libusb_open_device_with_vid_pid(libusb_context, VENDOR_ID, PRODUCT_ID);
        if (!dev_handle) {
            emit errorOccurred("장치를 찾을 수 없습니다. 연결 및 권한을 확인하세요.");
            return false;
        }

        if (libusb_kernel_driver_active(dev_handle, 0) == 1) {
            if (libusb_detach_kernel_driver(dev_handle, 0) != 0) {
                emit errorOccurred("커널 드라이버 분리 실패");
                return false;
            }
        }

        if (libusb_claim_interface(dev_handle, 0) < 0) {
            emit errorOccurred("인터페이스 요청 실패");
            return false;
        }

        emit statusUpdated("장치 연결 성공");
        return true;
    }

public slots:
    // 캡처 시작 슬롯 (GUI 스레드에서 호출)
    void startCapture() {
        if (!dev_handle) {
            emit errorOccurred("장치가 초기화되지 않았습니다.");
            return;
        }

        // --- 1. 소프트웨어 트리거 전송 ---
        unsigned char trigger_cmd[1] = { 0x01 };
        int transferred = 0;
        int r = libusb_bulk_transfer(dev_handle, BULK_EP_OUT, trigger_cmd, sizeof(trigger_cmd), &transferred, 1000);
        if (r < 0) {
            emit errorOccurred(QString("트리거 전송 실패: %1").arg(libusb_error_name(r)));
            return;
        }
        emit statusUpdated("트리거 전송 성공. 데이터 수신 대기 중...");

        // --- 2. 데이터 수신 (동기 방식, 실제 앱에서는 비동기 권장) ---
        unsigned char buffer[DATA_SIZE];
        r = libusb_bulk_transfer(dev_handle, BULK_EP_IN, buffer, DATA_SIZE, &transferred, 5000);
        if (r < 0) {
            emit errorOccurred(QString("데이터 수신 실패: %1").arg(libusb_error_name(r)));
            return;
        }

        if (transferred < DATA_SIZE) {
            emit errorOccurred(QString("데이터가 충분하지 않음: %1 bytes 수신").arg(transferred));
            return;
        }

        // --- 3. 데이터 처리 및 신호 발생 ---
        processData(buffer, transferred);
    }

signals:
    // 데이터 처리가 완료되었을 때 GUI로 보낼 신호
    void dataReady(const std::vector<uint16_t>& data);
    // 상태 메시지 업데이트를 위한 신호
    void statusUpdated(const QString& message);
    // 오류 발생을 알리는 신호
    void errorOccurred(const QString& message);

private:
    void processData(unsigned char* buffer, int length) {
        std::vector<uint16_t> adc_samples;
        adc_samples.reserve(NUM_SAMPLES);
        uint32_t* raw_data = (uint32_t*)buffer;

        for (int i = 0; i < NUM_SAMPLES; i++) {
            adc_samples.push_back((uint16_t)(raw_data[i] & 0x03FF));
        }

        emit statusUpdated(QString("%1개 샘플 처리 완료. 차트 업데이트 중...").arg(NUM_SAMPLES));
        emit dataReady(adc_samples);
    }

    libusb_context* libusb_context = nullptr;
    libusb_device_handle* dev_handle = nullptr;
};

// 메인 윈도우 클래스
class MainWindow : public QMainWindow {
    Q_OBJECT

public:
    MainWindow(QWidget* parent = nullptr) : QMainWindow(parent) {
        // --- UI 기본 설정 ---
        setWindowTitle("FX3 DAQ Professional");
        setMinimumSize(800, 600);

        // --- 위젯 생성 ---
        QPushButton* captureButton = new QPushButton("Capture Start");
        statusLabel = new QLabel("장치를 초기화 하세요...");
        statusLabel->setAlignment(Qt::AlignCenter);

        // --- 차트 설정 ---
        chart = new QChart();
        chart->setTitle("Real-time ADC Waveform");
        chartView = new QChartView(chart);
        series = new QLineSeries();
        chart->addSeries(series);

        QValueAxis* axisX = new QValueAxis;
        axisX->setRange(0, NUM_SAMPLES);
        axisX->setTitleText("Sample Index");
        chart->addAxis(axisX, Qt::AlignBottom);
        series->attachAxis(axisX);

        QValueAxis* axisY = new QValueAxis;
        axisY->setRange(0, ADC_MAX_VAL);
        axisY->setTitleText("ADC Value (10-bit)");
        chart->addAxis(axisY, Qt::AlignLeft);
        series->attachAxis(axisY);

        // --- 레이아웃 설정 ---
        QVBoxLayout* layout = new QVBoxLayout;
        layout->addWidget(captureButton);
        layout->addWidget(chartView, 1); // 차트가 남은 공간을 모두 차지하도록 설정
        layout->addWidget(statusLabel);

        QWidget* centralWidget = new QWidget;
        centralWidget->setLayout(layout);
        setCentralWidget(centralWidget);

        // --- DaqController를 별도 스레드로 이동 ---
        daqThread = new QThread(this);
        controller = new DaqController();
        controller->moveToThread(daqThread);

        // --- 시그널-슬롯 연결 ---
        connect(daqThread, &QThread::finished, controller, &QObject::deleteLater);
        connect(captureButton, &QPushButton::clicked, controller, &DaqController::startCapture);
        connect(controller, &DaqController::dataReady, this, &MainWindow::updateChart);
        connect(controller, &DaqController::statusUpdated, this, &MainWindow::updateStatus);
        connect(controller, &DaqController::errorOccurred, this, &MainWindow::showError);

        daqThread->start();

        // 컨트롤러 초기화 (스레드 시작 후)
        QMetaObject::invokeMethod(controller, "initDevice", Qt::QueuedConnection);
    }

    ~MainWindow() {
        daqThread->quit();
        daqThread->wait();
    }

public slots:
    void updateChart(const std::vector<uint16_t>& data) {
        QVector<QPointF> points;
        points.reserve(data.size());
        for (size_t i = 0; i < data.size(); ++i) {
            points.append(QPointF(i, data[i]));
        }
        series->replace(points);
        updateStatus("차트 업데이트 완료.");
    }

    void updateStatus(const QString& message) {
        statusLabel->setText(message);
        qDebug() << message;
    }

    void showError(const QString& message) {
        QMessageBox::critical(this, "Error", message);
        updateStatus("오류 발생. 대기 중...");
    }

private:
    QLabel* statusLabel;
    QChart* chart;
    QChartView* chartView;
    QLineSeries* series;

    QThread* daqThread;
    DaqController* controller;
};

#include "main.moc"

int main(int argc, char* argv[]) {
    QApplication a(argc, argv);
    MainWindow w;
    w.show();
    return a.exec();
}
