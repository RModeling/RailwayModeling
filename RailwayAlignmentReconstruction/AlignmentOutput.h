#pragma once

#include "dl_dxf.h"
#include "dl_creationadapter.h"
#include <dx_iface.h>
#include <drw_entities.h>

#include <QDialog>
#include <QInputDialog>
#include <QFileDialog>
#include <filesystem>
#include <QtWidgets/QDialog>
#include "ui_AlignmentOutput.h"
#include "PointCloud/renderingWidget.h"
#include <pcl/common/angles.h>
#include <QLabel>
#include <pcl\io\pcd_io.h>
#include "railwayalignmentspardialog.h"
#include "widget_progress.h"

#include <pcl/sample_consensus/sac_model_circle.h>
#include <pcl/sample_consensus/ransac.h>
#include <pcl/types.h> // for index_t, Indices
#include <pcl/sample_consensus/model_types.h>

#include <windows.h>
#include <sql.h>
#include <sqlext.h>
#include <iostream>
#include <fstream>
#include <string>

#include <codecvt>
#include <locale>

#pragma comment(lib, "odbc32.lib")
#pragma comment(lib, "odbccp32.lib")

//#include <boost/math/quadrature/gauss_kronrod.hpp> // Boost 数值积分

class A_ReRailwayAlignmentsParExtractProgress;
class A_railwayAlignmentsParExtractProgress;
class WidgetProgress;

QT_BEGIN_NAMESPACE
namespace Ui { class AlignmentOutputClass; };
QT_END_NAMESPACE

// 二维点结构
struct Point1 {
    double x, y;
    Point1(double x = 0, double y = 0) : x(x), y(y) {}

    // 向量减法
    Point1 operator-(const Point1& other) const {
        return Point1(x - other.x, y - other.y);
    }

    // 向量加法
    Point1 operator+(const Point1& other) const {
        return Point1(x + other.x, y + other.y);
    }

    // 向量数乘
    Point1 operator*(double scalar) const {
        return Point1(x * scalar, y * scalar);
    }

    // 向量模长
    double norm() const {
        return std::sqrt(x * x + y * y);
    }

    // 归一化向量
    Point1 normalized() const {
        double n = norm();
        return n > 0 ? Point1(x / n, y / n) : Point1(0, 0);
    }
};
// 圆弧结构
struct arc {
    double cx, cy, r, startAng, endAng;
    arc(double x = 0, double y = 0, double r = 0, double startAng = 0, double endAng = 0) : cx(x), cy(y), r(r), startAng(startAng), endAng(endAng) {}
};

class AlignmentOutput : public QDialog
{
    Q_OBJECT

public:

    struct label_points
    {
        QLabel* label;
        int label_index;
        Eigen::Vector3f point_3D;
        QString label_text;
        Eigen::Vector2f pos;
        double ang;
    };

    AlignmentOutput(MyCloudPtr mycloud_, vector<Vector3d> stakeID_distance_2, QWidget* parent);
    ~AlignmentOutput();

    QMetaObject::Connection viewerEvent_callback;
    vector<Point> selectedPolygon;						//记录选取的待裁剪多边形

    struct alignmentElement//线形元素参数
    {
        string name;
        Point1 startPt;
        Point1 endPt;
        double R;
        double length;
        bool isCCW;//偏转的方向
        Point1 center;//圆心
        Vector3d intersection;//圆弧对应的前后直线部分的交点

        Point1 entryDir;//缓和曲线入曲线切线反方向，注意出曲线
        double dir_sign;//缓和曲线方向系数
        double A;//缓和曲线参数A
    };

    struct chaqiPara//插旗参数
    {
        double start;//起点里程
        double end;//终点里程
        string attribute;//属性
    };

    vector<alignmentElement> vec_alignmentElements;//保存线形元素参数

    struct distance_property //里程属性对
    {
        double distance;
        string property;
        Vector3d pos;
    };

    struct alignments_name_length //记录各类型曲线长度
    {
        double length;
        string alignments_name;
    };

    std::vector<std::string> splitString(const std::string& str, char delimiter);//依据空格分割文本

    bool importSpaceDelimitedTxtToMdb(const std::string& txtPath, const std::string& mdbPath, const std::string& excelName);//将txt导入数据库

    vector<double> arc_alignments;
    vector<alignments_name_length> alignments_name_length_vec;//记录曲线名称及长度
    std::vector<label_points> label_vec;//存储添加属性的label
    std::vector<label_points> label_vec_lines_vertical;//存储ZH HY YH HZ里程标签label
    std::vector<label_points> label_vec_100m;//存储百米桩里程标签label
    std::vector<label_points> label_vec_JD;//存储直线段交点标签label
    std::vector<vector<label_points>> label_vec_biazhu;//存储直线段交点标注标签label
    vector<label_points> pointsID_biaozhu;//点号标注
    vector<std::vector<Point1>> alignments;//存储非圆弧段的采样点，注意点的顺序
    vector<arc> arcs;//存储圆弧
    distance_property dis_pro;//记录输入里程和属性
    std::vector<distance_property> vec_dis_pro;//记录里程属性对数组

    RenderWidget* renderWidget_ = nullptr;
    MyCloudPtr mycloud;
    void setContentWidget(RenderWidget* render);
    void update_label_pos();//更新label位置
    void dis_loc();//里程定位
    void addProperty();//添加属性
    void saveDxf();//保存Dxf
    void saveMdb();//保存Mdb
    void inputStakePoint();//添加属性表
    void deleteProperty();//删除属性编辑
    void do_delete(vector<Point>& polygon);//执行删除操作
    void clearProperty();//清空属性编辑
    void polygonMode_delete();//删除选中区域的特征点
    void startFitting();//开始拟合线形
    void readData();//读入数据
    void getTrainPointsAndStakeId(vector<Vector3d>& trainCenterPts, vector<Vector3d>& stakeId);//获取点和里程
    void drawCircle_temp(pcl::PointXYZ& centerPoint, float& R, QString temp_cirle);
    void drawRawDataPoints();//绘制原始点位
    long ccltNearestPointIndex(const Vector3d& ref_point, const vector<Vector3d>& curve);//计算最近点

    void segmentLine(vector<Vector3d>& points, vector<int>& flags, double dis, vector<int> flag_local);//直线段分割
    void segmentCircle(vector<Vector3d>& points, vector<int>& flags, double dis, vector<int> flag_local);//圆弧线段分割
    void segmentCircle_fixedR(vector<Vector3d>& points, vector<int>& flags, double dis, vector<int> flag_local, double R);//固定半径拟合圆弧
    void reStartWorkIstrue();//reStartWork信号传来，reStartWork 设为true,后续圆弧拟合时半径固定
    vector<double> mvecR;//拟合的参数半径

    void updateRailwayAlignmentsExtractProgress(int p);
    vector<vector<Vector3d>> segmentPoints(vector<Vector3d> points);//分割线形端点
    vector<Vector3d> optimize(vector<vector<Vector3d>> points_segments);
    void dbscanCluster(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, float eps, int minPts, std::vector<pcl::PointIndices>& clusters);
    vector<double> calculateGradient(vector<Vector3d> points, vector<int>& flags, int step);
    vector<double> calculateCurve(vector<Vector3d> points, vector<int>& flags, int step);
    vector<Vector3d> stakeID_distance_2;//存储设置断链后的全线里程

    vector<Vector3d> dis_points;//记录最开始读入的里程和坐标，用于后续计算拟合偏差 里程-X-Y
    vector<Vector3d> op_points;//记录优化后点的坐标和里程，用于后续计算拟合偏差    里程-X-Y

    void insertLinePoints(pcl::PointCloud<pcl::PointXYZ>& cloud_, float step_k);
    void alignmentParaShow();//显示线形拟合后结果
    void calcuateDiff();//计算拟合的偏移量
    void calcuateAlignmentPoints();//计算拟合后的节点，用于与原始点计算拨距
    void alignmentParaOptimization();//线形参数优化

    std::vector<double> simulated_annealing(const std::vector<double>& initial_params,
        std::function<std::vector<double>(const std::vector<double>&)> proposal_distribution,
        std::function<double(const std::vector<double>&)> target_distribution,
        double initial_temperature, double cooling_rate, int num_iterations);//模拟退火

    double optimization_flag = 0;//标记是否完成优化
    double shift_RMSE = 0;//定义整条线路得拨距RMSE,用于模拟退火

    vector<Vector3d> tedaqiaochaqi(double start, double end);//特大桥插旗
    vector<Vector3d> tedaqiaochaqi_line(Point1 startPt, Point1 endPt);//特大桥插旗_直线部分采样
    vector<Vector3d> tedaqiaochaqi_arc(Point1 startPt, Point1 endPt, int flag);//特大桥插旗_圆弧部分采样
    vector<Vector3d> tedaqiaochaqi_spiral_en(Point1 startPt, double length,int flag);//特大桥插旗_入缓和曲线部分采样
    vector<Vector3d> tedaqiaochaqi_spiral_ex(Point1 startPt, double length,int flag);//特大桥插旗_出缓和曲线部分采样
    vector<Vector3d> handongchaqi(double distance);//涵洞插旗

    vector<Vector3d> line_sample(Point1 startPt, Point1 endPt, double dis);//直线采样
    vector<Vector3d> arc_sample(Point1 startPt, Point1 endPt, Point1 cen, double arc_length, double R, bool isCCW, double dis);//圆弧部分采样
    vector<Vector3d> spiral_en_sample(Point1 startPt, double lo1, double R1, Point1  entryDir, bool dir_sign, double dis_);//入缓和曲线采样
    vector<Vector3d> spiral_ex_sample(Point1 startPt, double lo2, double R, Point1  entryDir, bool dir_sign, double dis_);//出缓和曲线采样

    void getLineAlignmentPt(Vector3d dis_points, int alignments_flag);//获取直线线形上的拟合点,传入参数为原始点坐标和该原始点对应的线形段序号
    void getArcAlignmentPt(Vector3d dis_points, int alignments_flag);//获取圆弧曲线线形上的拟合点,传入参数为原始点坐标和该原始点对应的线形段序号
    void getSpiralAlignmentPt(Vector3d dis_points, int alignments_flag);//获取缓和曲线线形上的拟合点,传入参数为原始点坐标和该原始点对应的线形段序号

    bool reStartWork = false;//标志是否修改参数，重新计算原始点和拟合点残差

    railwayAlignmentsParDialog* showDiff = nullptr;//原始点与优化点偏差窗口
    railwayAlignmentsParDialog* showRailwayAlignmentsParDialog = nullptr;//铁路线形参数窗口
    A_railwayAlignmentsParExtractProgress* railwayThread;//铁路线形提取进度条
    A_ReRailwayAlignmentsParExtractProgress* ReRailwayThread;//铁路线形提取进度条
    WidgetProgress* dlg;//铁路线形提取进度条窗口

    vector<Vector3d> stakeID_distance;//存储截取横断面所用的全线里程
    vector<vector<Vector3d>> K_Dis;//存储各段线形的起始桩号
    vector<string> railwayAlignmentsName;//中心线点链分割后的线形名称
    vector<vector<Vector3d>> points_segments;//分段点
    vector<Eigen::VectorXf> lines_coefficients;//保存ransac拟合直线方程参数
    vector<vector<Vector3d>> lines_points;//保存分割的直线段端点
    vector<vector<Vector3d>> lines_points_stakeID;//保存分割的直线段端点里程
    vector<string> lines_intersections_vertical_stakeID;//存储标注里程处的里程text,用于界面显示
    vector<string> lines_intersections_vertical_stakeID_op;//存储标注里程处的里程text,用于dxf保存
    vector<string> lines_100m_vertical_stakeID_op;//存储标注里程处的里程text,用于dxf保存

    //三个图层 1分割后的中心点2直线端点与交点连线3分割点处标注

    vector<vector<Vector3d>> lines_intersections;//保存交线端点，用于绘制dxf
    vector<vector<Vector3d>> lines_intersections_op;//保存交线端点，用于绘制dxf

    vector<vector<Vector3d>> lines_intersections_vertical;//保存直线端点垂直标线端点，用于绘制dxf
    vector<vector<Vector3d>> lines_intersections_vertical_op;//保存直线端点垂直标线端点，用于绘制dxf
    vector<vector<Vector3d>> lines_100m_vertical_op;//保存直线端点垂直标线端点，用于绘制dxf
    
    vector<Vector3d> tedaqiaochaqi_points;//保存特大桥插旗点
    vector<chaqiPara> chaqiPara_vec;//插旗参数

    vector<double> cur;//保存每个点的曲率
    vector<Vector3d> segment_pts_cur;//保存线形分段点曲率
   /* trainStation_* m_trainStation;*/

public slots:
    void recalculatePara_fitting(std::vector<int> delete_id);//删除点位后，要重新拟合
    void recalculatePara2(std::vector<double> vecR, std::vector<double> lo_before, std::vector<double> lo_after);//修改半径和缓和曲线长后，重新计算
    void recalculatePara1(vector<vector<Vector3d>> segmentsEndPointsIndex);
Q_SIGNALS:
    void startFittingAlignment();//通知trainStation开始拟合线形
    void emitTrainPoints1(vector<Vector3d>& left_train_sample, vector<Vector3d>& right_train_sample);//发射轨道中心点
    void segmentsEndPointsIndex_(vector<vector<Vector3d>> segmentsEndPointsIndex);//发射接收到各段线形端点桩号
    void stakeID_distance_(vector<Vector3d> stakeID_distance);
    void emitVecR(vector<double> vecR);//传递参数半径
    void emitReStartWork(bool ReStartWork);//传递是否重新计算信号
private:
    Ui::AlignmentOutputClass *ui;
    
};

class A_railwayAlignmentsParExtractProgress : public ProgressWorker {
    Q_OBJECT
protected:
    void run() override;
public:
    A_railwayAlignmentsParExtractProgress(AlignmentOutput* m_AlignmentOutput);
signals:
    void progress(int p, const char* msg);
public:
    void startWork();
    void getTrainPoints(vector<Vector3d>& left_train_sample, vector<Vector3d>& right_train_sample);
    vector<Vector3d> m_left_train_sample;
    vector<Vector3d> m_right_train_sample;
    AlignmentOutput* m_AlignmentOutput;
    pcl::PointCloud<pcl::PointXYZI> cloud_return;
};//提取轨道线形参数

class A_ReRailwayAlignmentsParExtractProgress : public ProgressWorker {
    Q_OBJECT
protected:
    void run() override;
public:
    A_ReRailwayAlignmentsParExtractProgress(AlignmentOutput* m_AlignmentOutput);
signals:
    void progress(int p, const char* msg);
    void reStartWork();//重新计算参数信号
public:
    void startWork();
    void getTrainPoints(vector<Vector3d>& left_train_sample, vector<Vector3d>& right_train_sample);
    void getSegmentsEndPoints(vector<vector<Vector3d>> segmentsEndPoints);
    void getStakeIdDistance(vector<Vector3d> stakeIdDistance);
    void getVecR(vector<double> vecR);
    void getReStartWork(bool reStartWork);
    vector<Vector3d> m_left_train_sample;
    vector<Vector3d> m_right_train_sample;
    AlignmentOutput* m_AlignmentOutput;
    vector<vector<Vector3d>> m_segmentsEndPoints;
    vector<Vector3d> m_stakeIdDistance;
    pcl::PointCloud<pcl::PointXYZI> cloud_return; // 读入点云    
};//重新提取轨道线形参数

template <typename PointT>
class FixedRadiusCircleModel : public pcl::SampleConsensusModelCircle2D<PointT>
{
public:
    // 引入所有需要的类型
    using Indices = pcl::Indices;
    using PointCloud = typename pcl::SampleConsensusModel<PointT>::PointCloud;
    using PointCloudPtr = typename pcl::SampleConsensusModel<PointT>::PointCloudPtr;
    using PointCloudConstPtr = typename pcl::SampleConsensusModel<PointT>::PointCloudConstPtr;


    FixedRadiusCircleModel(const PointCloudConstPtr& cloud, double radius, bool random = false)
        : pcl::SampleConsensusModelCircle2D<PointT>(cloud, random), fixed_radius_(radius)
    {
        this->sample_size_ = 2; // Only need 2 points to determine center when radius is fixed
        this->model_size_ = 3;  // Still storing (x, y, r) though r is fixed
    }

    FixedRadiusCircleModel(const PointCloudConstPtr& cloud, const Indices& indices,
        float radius, bool random = false)
        : pcl::SampleConsensusModelCircle2D<PointT>(cloud, indices, random), fixed_radius_(radius)
    {
        this->sample_size_ = 2;
        this->model_size_ = 3;
    }

    bool computeModelCoefficients(const Indices& samples,
        Eigen::VectorXf& model_coefficients) const override
    {
        // Check input validity
        if (samples.size() != 2)
        {
            PCL_ERROR("[FixedRadiusCircleModel::computeModelCoefficients] Invalid number of samples (%zu)!\n", samples.size());
            return false;
        }

        model_coefficients.resize(3);
        const PointT& p1 = (*this->input_)[samples[0]];
        const PointT& p2 = (*this->input_)[samples[1]];

        // Calculate the perpendicular bisector of p1 and p2
        float mid_x = (p1.x + p2.x) / 2.0f;
        float mid_y = (p1.y + p2.y) / 2.0f;

        float dx = p2.x - p1.x;
        float dy = p2.y - p1.y;

        // The center lies along the perpendicular bisector at distance 'fixed_radius_' from both points
        // We need to solve: sqrt((mid_x + t*dy - p1.x)^2 + (mid_y - t*dx - p1.y)^2) = fixed_radius_
        // This simplifies to t^2*(dx^2 + dy^2) = fixed_radius_^2 - (dx^2 + dy^2)/4

        float L_sq = dx * dx + dy * dy;
        float t_sq = (fixed_radius_ * fixed_radius_) / L_sq - 0.25f;

        if (t_sq < 0.0f)
        {
            // Points are too far apart for given radius
            return false;
        }

        float t = sqrt(t_sq);

        // Two possible solutions (we'll take the first one)
        model_coefficients[0] = mid_x + t * dy;  // x-coordinate of center
        model_coefficients[1] = mid_y - t * dx;  // y-coordinate of center
        model_coefficients[2] = fixed_radius_;   // fixed radius

        return true;
    }

    bool isSampleGood(const Indices& samples) const override
    {
        if (samples.size() != 2)
            return false;

        const PointT& p1 = (*this->input_)[samples[0]];
        const PointT& p2 = (*this->input_)[samples[1]];

        // Check if points are too far apart for the fixed radius
        float dx = p2.x - p1.x;
        float dy = p2.y - p1.y;
        float distance_sq = dx * dx + dy * dy;

        return (distance_sq <= 4 * fixed_radius_ * fixed_radius_);
    }

private:
    float fixed_radius_;
};

inline double degreesToRadians(double degrees) {
    return degrees * M_PI / 180.0;  // M_PI 需包含 <cmath>
}

class RotatedLabel : public QLabel {
public:
    explicit RotatedLabel(QWidget* parent = nullptr, int angle = 0)
        : QLabel(parent), m_angle(angle) {
        setAlignment(Qt::AlignCenter);
        setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    }

    void setRotationAngle(int angle) {
        m_angle = angle;
        updateGeometry();
        // 强制父容器更新
        if (parentWidget()) {
            parentWidget()->updateGeometry();
            parentWidget()->adjustSize();
        }
    }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing);
        painter.translate(width() / 2, height() / 2);
        painter.rotate(m_angle);

        QFontMetricsF fm(font());
        QRectF textRect = fm.tightBoundingRect(text());
        painter.drawText(
            -textRect.width() / 2,
            (fm.ascent() - fm.descent()) / 2.0,
            text()
        );
    }

    QSize sizeHint() const override {
        QFontMetricsF fm(font());
        QRectF textRect = fm.tightBoundingRect(text());

        QTransform transform;
        transform.rotate(m_angle);
        QRectF rotatedRect = transform.mapRect(textRect);

        return rotatedRect.toRect().size() + QSize(20, 20);
    }

private:
    int m_angle = 0;
};