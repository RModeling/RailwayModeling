#ifndef TRAINSTATION__H
#define TRAINSTATION__H


#include <cstdio>
#include <QDialog>
#include <pcl\io\pcd_io.h>
#include <pcl\point_cloud.h>
#include <pcl\point_types.h>
//#include <pcl\visualization\pcl_visualizer.h>
#include <pcl/search/kdtree.h>
#include <pcl/features/boundary.h>
#include <pcl/features/normal_3d.h>
#include <pcl/features/normal_3d_omp.h>
#include <pcl/surface/texture_mapping.h>
#include <pcl/surface/impl/texture_mapping.hpp>
//#include <pcl/visualization/common/common.h>
#include <pcl/filters/approximate_voxel_grid.h>
#include <pcl/filters/radius_outlier_removal.h>

#include <pcl/octree/octree_pointcloud_voxelcentroid.h>

//#include <pcl/visualization/pcl_visualizer.h>
//#include <pcl/visualization/pcl_plotter.h>

#include <pcl/octree/octree.h>
#include <pcl/octree/octree_search.h>
#include <pcl/segmentation/region_growing.h>
#include <pcl/filters/extract_indices.h>
#include <omp.h>
#include<qprogressdialog.h>
#include <QApplication>
#include <QPainter>
#include <QImage>
#include <QRgb>
#include <QLabel>
#include <QStandardItemModel>
#include <QButtonGroup>
#include "widget_progress.h"
#include "FileIO.h"
#include "modularFunction.h"
#include "PointCloud/renderingWidget.h"
#include "MyCloud.h"
#include "Display.h"
#include "Solvepara.h"
#include "ransac.h"
#include "train_edit.h"
#include "train_keypoint_edit.h"
#include <QPixmap>
#include <QMouseEvent>
#include <QWheelEvent>
#include <QHBoxLayout>
#include"train_edit.h"
#include"show_img.h"
#include"trainSemanticPoints.h"
#include "railwayalignmentspardialog.h"
#include "Z_RMSE.h"
#include <QInputDialog>
#include <filesystem>
namespace fs = std::filesystem;

#include "AlignmentOutput.h"
#include "CAD.h"

class ReRailwayAlignmentsParExtractProgress;
class railwayAlignmentsParExtractProgress;
class railwayAlignmentsParExtractWidgetProgress;
class RenderWidget;
struct Point;
class MyCloud;
class trainSemanticPoints;
QT_BEGIN_NAMESPACE
namespace Ui { class trainStation_; }
QT_END_NAMESPACE


struct key_point
{
    string Name;
    pcl::PointXYZ pt;
};


class trainStation_ : public QDialog
{
    Q_OBJECT

public:
    
	double startPt = 0;//横断面截取起点桩号
	double distance = 0;//起点里程
	double distance_end = 0;//终点里程
	double step = 0;
	double sectionWidth = 0;
	double sectionLong = 0;//横断面长度(左)
	double sectionLong2 = 0;//横断面长度(右)

    int sectionFileNum = 0;

    int guiDingNumber = 0;

    struct label_dis
    {
        QLabel* label;
    };

    struct railway
    {
        std::vector<vector<Eigen::Vector3d>> way;
        vector<Vector3d> stakeID_distance;//桩号+里程
    };

    struct centerpoint
    {
        Vector3d points;//中心点三维坐标
        Vector3d l_points;//左轨三维坐标
        Vector3d r_points;//右轨三维坐标
        double dis=0;//里程
    };

    struct switchCenterPoint
    {
        Vector3d points;//岔心三维坐标
        double dis=0;//里程
    };

    vector<vector<centerpoint>> centerPointChains;//断点截出的中心点链
    vector<vector<centerpoint>> differentRailCenterPoints;//不同线路的中心点
    vector<switchCenterPoint> switchCenterPoints;//岔心

    trainStation_(RenderWidget* parent = nullptr);
    ~trainStation_();

    void drawCircle_temp(pcl::PointXYZ& centerPoint, float& R, QString temp_cirle);
    void callBack_seedFeaturePoints(Eigen::Vector3f& worldPoint);//选择定里程的特征点
    vector<Vector3d> dis_feature_points;//定里程的特征点
    void add_section();//手动添加横断面
    void do_AddSection(Eigen::Vector3f& worldPoint);
    void update_distance();
    void get_update_center_point(Eigen::Vector3f& worldPoint);
    void generate_stakeID_2(double reference=0);//加密中心点设置里程
    void show_index();
    void get_index(Eigen::Vector3f& worldPoint);
    void generate_distance_id();
    void get_center_point(Eigen::Vector3f& worldPoint);
    

    int Num_draw = 0;

    vector<int> breakPointID;//存储断链点的id
    vector<vector<Vector3d>> K_Dis;//存储各段线形的起始桩号

    std::vector<vector<label_points>> label_vec_sec;
    std::map<vector<label_points>, QString> label_vmap_sec;
    std::vector<label_points> label_vec;
    std::vector<label_points> label_vec_1;
    pcl::PointCloud<pcl::PointXYZ> feature_Points;
    QProcess* process;

    RenderWidget* renderWidget_ = nullptr;
    QMetaObject::Connection pickPoint_connection;
    show_img *dialog = nullptr;

    trainSemanticPoints* trainsemanticpoints = nullptr;


    map<int, string> Name_Id;
    void setInputCloud(MyCloud& ct) { mycloud = ct; };
    int outPut_index;
    pcl::PointCloud<pcl::PointXYZ>::Ptr input_Section;
    QString key_Points_name;
    int mycloud_index;
    void setOutputCloud(pcl::PointCloud<pcl::PointXYZ>::Ptr input, QString name, int index) { input_Section = input; key_Points_name = name; mycloud_index = index; };
    void viewCloud();
    void viewCloud_cut();
    void viewCloud_cut_inver();

    void selectPoints_pointMode();
    void pointSelect_callback(Eigen::Vector3f& worldPoint);
    void selectPointsClouds_polygon(PointCloudT& outCloud);
    void selectPointsClouds_fromPolyon_withIntensity(pcl::PointCloud<pcl::PointXYZI>& outCloud);
   
    AlignmentOutput* alignmentOutput = nullptr;
    RenderWidget* subRenderWidget_Alignment = nullptr;
    CAD* cad = nullptr;

    train_keyPoint_Edit* showCross_key = nullptr;
    RenderWidget* subRenderWidget_ = nullptr;
    RENDER_COLOR_MODE type;
    void setupShow_dig(int add_label_index);
    void update_Rect(pcl::PointXYZ p);
    void addLabel();
    void addLabel_forKeyPointsChanges();
    void showLabel();
    void dis_local();
    std::vector<pcl::KdTreeFLANN<pcl::PointXYZ>> kdtree_vec;//储存每一个截面的kdtree
    void begin_add();
    void doAdd_label(Eigen::Vector3f& worldPoint);
    int add_label_index=0;
    void add_label(QString qs, pcl::PointXYZ pt, Eigen::Vector2f pos_);
    void complete_Edit(std::vector<label_points> label_edit, int index);

    void beginEdit();
    void doEdit(Eigen::Vector3f& worldPoint);
    void update_label_pos();
    void read_img();
    void selectPoints_polygonMode();
    void polygonSelect_callback(vector<Point>& polygon);
    void segment();
    void segment_by_property();

    void generate_stakeID();
    void save_trail_centerPt();//保存轨道点及轨道中心点
    void save_Property_label();//保存横断面特征点
    void saveSwitchCenterPoints();//保存岔心
    void sort_by_distance();//横断面特征点排序
	void insertLinePoints(pcl::PointCloud<pcl::PointXYZ>& cloud_, float step_k);//线性插值
    void railwayAlignmentsExtract();//铁路线路线形恢复
	void updateRailwayAlignmentsExtractProgress(int p);//更新铁路轨道线形提取进度
	void segmentCircle(vector<Vector3d>& points, vector<int>& flags, double dis, vector<int> flag_local);//圆弧线段分割
	void segmentLine(vector<Vector3d>& points, vector<int>& flags, double dis, vector<int> flag_local);//直线段分割
	void recalculatePara(vector<vector<Vector3d>> segmentsEndPointsIndex);//修改线形几何单元端点桩号后，重新计算几何单元参数
    void doNextRail();//编辑下一条轨道线
    void clearRail();//清空轨道数据
    void clearSection();//编辑下一个数据
    void selectSwitch_polygonMode();//选择道岔所在区域
    void polygonMode_switchSelect();//道岔区域多边形选择
    void readDom();//轨道中线模块读入DOM
    void crossCenterPtExtracting(double x, double y);//提取岔心点
    void openExistingTrainCenterPointsProject();


    void dxfOutput();//平面DXF输出
    void dxfProfileOutput();//纵断面DXF输出

    vector<QVector3D> getCenterPt()
    {
        return centerPoints;
    };

    double getStartPt()
    {
        return startPt;
    };

    double getDistance()
    {
        return distance;
    };

    double getStep()
    {
        return step;
    };

    double getSectionWidth()
    {
        return sectionWidth;
    };

    double getSectionLong()
    {
        return sectionLong;
    };


    const PointCloudT& getMidLine(int index) const { return pointLine_[index]; }
    const string& getCloudName() const { return mycloud.fileBaseName; }

Q_SIGNALS:
    void distance_setText(QString Text);
	void sectionStep_2_setText(QString Text);
    void distance_clear();
    void sectionStep_2_clear();
    void sectionStep_clear();
    void sectionLong_clear();
    void sectionLong_2_clear();
    void comboBox_3_clear();
    void comboBox_3_addItem(QString crossCloudName);
    void comboBox_4_clear();
    void comboBox_4_setAdj();
    void comboBox_5_setAdj();
    void comboBox_6_setAdj();
    void comboBox_4_addItem(QString crossCloudName);
    void comboBox_5_addItem(QString crossCloudName);
    void comboBox_6_addItem(QString crossCloudName);
    void comboBox_5_clear();
    void comboBox_6_clear();

    void needPassComboBox_5and6_index();
    void deleteSectionClouds();//部分横断面处理完毕
    void singleLineSaved(int index);
    void multiLineSaved(int size);
    void checkEditClouds();
    void checkEdit_Property();
    void drawCrossClouds(MyCloudPtr& cloud_v, pcl::PointCloud<pcl::PointXYZ>& keyClouds, Vector3d normal);
    void drawTrainCenterClouds(MyCloudPtr& cloud_v);//加载轨道及中心点
	void emitTrainPoints(vector<Vector3d>& left_train_sample, vector<Vector3d>& right_train_sample);//发射
	void segmentsEndPointsIndex_(vector<vector<Vector3d>> segmentsEndPointsIndex);//发射接收到各段线形端点桩号
	void stakeID_distance_(vector<Vector3d> stakeID_distance);
    void emitNumDraw(int num);
    void emitZRMSE(double lZRMSE, double rZMSE, double cZRMSE);
    void showVerticalSection(MyCloudPtr& myCloud);
    void DownSample(MyCloudPtr& myCloud,string name);
   
	
    void vertifiedWholeCloud(pcl::PointCloud<pcl::PointXYZRGBA>& midlineCloud);


protected:
    void paintEvent(QPaintEvent* event) override;

private:
    Ui::trainStation_* ui;
    MyCloud mycloud; // 读入初始点云
    //MyCloud mycloud_2d; // 读入初始点云
    vector<vector<Vector3d>> points_segments;// 存储分割好的且按y从小到大排序的点链

    int comboBox_5_currentIndex;
    int comboBox_6_currentIndex;

    /*轨道点及轨道中心点*/
    Vector3d referenceCenterPt;//轨道中心点参考点
    int referenceCenterID=0;//轨道中心点参考点桩号
    double centerPtStartDistance=0;//起点里程
    double stakeIdStep = 1000;
    double center_step=1;//中心点间隔
    Vector3d start_pt;//以左轨增长的起点作为线路起点，便于后续排序
    vector<Vector3d> left_dense;//左轨插值点
    vector<Vector3d> right_dense;//右轨插值点
    vector<vector<Vector3d>> points_segment_left;
    vector<vector<Vector3d>> points_segment_right;
    vector<PointT> seed_points;//左右轨四个种子点
    vector<MyCloudPtr> left_center_right;//保存用于渲染的轨道及中心点云
    vector<Vector3d> left_train_sample;//左轨采样点
    vector<Vector3d> left_train;//左轨
    vector<Vector3d> left_train_stake;//左轨桩点
    vector<Vector3d> left_train_stake_1;//左轨桩点
    vector<Vector3d> right_train_sample;//右轨采样点
    vector<Vector3d> right_train;//右轨
    vector<Vector3d> right_train_stake;//右轨桩点
    vector<Vector3d> trainCenter;//中心点
    vector<vector<Vector3d>> sub_trainCenterPt;
    std::vector<vector<Eigen::Vector3d>> trainCenterPt;//左轨点-右轨点-轨道中心点
    std::vector<vector<Eigen::Vector3d>> trainCenterPt_sample;//左轨点-右轨点-轨道中心点
    std::vector<int> section_Index;
    double train_length=0;//处理轨道数据长度

    vector<Vector3d> stakeID_distance_first_dis;//存储依据参考点设置的全线里程
    vector<Vector3d> stakeID_distance_2;//存储设置断链后的全线里程
    vector<Vector3d> stakeID_distance;//存储截取横断面所用的全线里程

	vector<Vector3d> railwayAlignmentsExtractLeft;//左轨初始采样点
	vector<Vector3d> railwayAlignmentsExtractRight;//右轨初始采样点
	vector<string> railwayAlignmentsName;//中心线点链分割后的线形名称
    int railwayNum = 0;//记录处理的轨道数量

    vector<railway> railway_all;

    pcl::PointCloud<pcl::PointXYZ> cloud_l;//存储加密的轨道中线点
    pcl::PointCloud<pcl::PointXYZ> cloud_r;//存储加密的轨道中线点
    pcl::PointCloud<pcl::PointXYZ> cloud_c;//存储加密的轨道中线点
     /************/

    std::vector<std::vector<std::vector<double>>> points;//绘制图像线段点
    std::vector<std::vector<double>> label_img;//存储里程标注 stratXY-endXY-distance

    /*横断面生成*/
    Vector3d referenceSectionPt;//横断面截取参考点
    
    vector<MyCloudPtr> mycloud_vec;//横断面点云
    vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> mycloud_section;
    std::vector<Vector6d> sectionNormal_;//横断面中心点及法向
    vector<Eigen::Vector3d> sectionNormal;//横断面法向
    vector<Eigen::Vector3d> sectionNormal_left;//横断面左侧向量
    vector<Eigen::Vector3d> sectionNormal_right;//横断面右侧向量
    vector<vector<key_point>> key_pt_vec;
    vector<Vector3d> stakeID;//横断面桩点(存储桩号，断面左端点与桩点距离，断面右端点与桩点距离)
    vector<Vector3d> segmentStartPoints;//双轨分段点

 
    vector<QVector3D> centerPoints;//存储横断面导入的轨道中心点
    vector<Eigen::Vector3d> centerPointNormal;//中心点法向
    vector<Eigen::Vector3d> centerPointNormal_left;//中心点->左轨点向量
    vector<Eigen::Vector3d> centerPointNormal_right;//中心点->右轨点向量
   
    vector<Vector3d> stakeID_distance_section;//桩号+里程
    /************/

    /**************岔心***************/
    std::vector<vector<Eigen::Vector3d>> trainCenterPt_image;//左轨点-右轨点-轨道中心点

    vector<vector<vector<double>>> center_region;//岔心及轨缝大致区域
    Vector3d regionCenterPt;//轨缝大致区域中心
   /*********************************/

    pcl::PointCloud<pcl::PointXYZI> cloud_return;


    QMetaObject::Connection viewerEvent_callback;
    vector<Point> rectangleORpolygon;						//记录选取的待裁剪多边形

    PointCloudT::Ptr inside_points;  //框选范围内的点//
    vector<int> inside_points_id;

    pcl::PointCloud<pcl::PointXYZ>::Ptr selectPickPoints;

    PointCloudT outPointCloud;
    PointCloudT restPointCloud;
    pcl::PointCloud<pcl::PointXYZI> restPointCloud_Intensity;


    /**
     * 轨道线路模块
     */


    PointT seedPoint;

    PointCloudT seedPointClouds;
    PointCloudT points_mid;


    PointT fixPoint_single_line;
    bool inOrder = false;

    //QMetaObject::Connection viewerEvent_callback;


    PointCloudT::Ptr pointsFORpolyline;                      //记录样本点、插值点、曲线点，整个流程中去更新它
    PointCloudT::Ptr pointsFORpolyline2;                     // 复制出来的用
    PointCloudT::Ptr pointsFORpolyline_mid;
    vector<Vector3d> mid_center_points;                             //轨道中心点
    float xmid, ymid;


    vector<PointCloudT> pointLine_;                     //存放所有的车道线，每条一个vector<i>
    vector<int> offsetPoints;                           //记录偏移点的索引
    pcl::search::KdTree<PointT>::Ptr polyLineTree;      //记录车道线样本点kdtree
    vector<Point> selectedPolygon;						//记录选取的待裁剪多边形

    PointCloudT::Ptr samplePolylinePoints;              //记录插值前的样本点
    bool insertOnce = false;                            //判断插值状态，方便记录插值前的样本点

    std::pair<pcl::PointCloud<pcl::PointXYZ>::Ptr, QColor> midLineActor;
    std::vector<std::pair<pcl::PointCloud<pcl::PointXYZ>::Ptr, QColor>> lineActor_vec;      //保存线对象，并保存它在窗口中显示的颜色以便于在ui.lineSelectComboBox中用颜色区分不同的车道线
    railwayAlignmentsParDialog* showRailwayAlignmentsParDialog = nullptr;//铁路线形参数窗口
    Z_RMSE* showZRMSE = nullptr;//显示轨道点及中心点高差中误差
public:
    pcl::PointCloud<pcl::PointXYZ> centerLineCloud_C;
	railwayAlignmentsParExtractProgress* railwayThread;//铁路线形提取进度条
	ReRailwayAlignmentsParExtractProgress* ReRailwayThread;//铁路线形提取进度条
	WidgetProgress* dlg;//铁路线形提取进度条窗口

    void getComBox_5and6currentIndex(int index1,int index2);
    int getmycloudsize();
    void generateSamplePoint();//生成采样点
    vector<vector<Vector3d>> segmentPoints(vector<Vector3d> points);//分割点链
    vector<vector<Vector3d>> segmentPoints(vector<Vector3d> points, bool inOrder);//分割点链
    vector<Vector3d> optimize(vector<vector<Vector3d>> points_segments);//优化_多线形
    vector<Vector3d> optimize_single(vector<Vector3d> points_segments);//优化_单一线形

    void addPoints();

    void extractTrackClouds();                          //提取轨道点云
    void extractTrackClouds_in_2d(pcl::PointCloud<pcl::PointXYZI>& cloud);
    void moveOutNoice();

    void InputData();
    void selectSeed();                                  //选取种子点槽函数
    void getMidPoint(PointT& pt, MyCloud& mycloud, Eigen::Vector3f& ref_direct);     //优化成中心点    
    void getMidPoint_withLine(PointT& pt, MyCloud& mycloud, Eigen::Vector3f& ref_direct);

    void getGrowingDerection_track(PointT& pt_seed, PointCloudT& cloud, Eigen::Vector3f& ref_direc, PointCloudT& Pt);
    void getGrowingDerection_elect(PointT& pt_seed, PointCloudT& cloud, Eigen::Vector3f& ref_direc, PointCloudT& Pt);
    void getGrowingDerection_elect_ex(PointT& pt_seed, PointCloudT& cloud, Eigen::Vector3f& ref_direc, PointCloudT& Pt);

    void generateSamplePointLine_elect();                    //自动生成样本点 for 电力线
    void addSamplePoint();                             //手动添加样本点槽函数
    void generateSamplePointDone();                     //完成手动选取样本点

    void get_parallel_track();
    void getTrack(float setp, int k, int zy, float& detX, float& detY);
    void getMidLineTrack();
    void selectOffsetPoints_polygonMode();              //选取区域内偏移点槽函数
    void polygonMode_delete();
    void deleteOffsetPointsUndo();
    void deleteOffsetPointsDone();	                        //删除偏移点的方法函数       

    void intersetEdit();                                //样本点插值方法
    void insertUndo();
    void showCurve();                                //显示车道曲线
    void showOhterCurve();
    void showMidlineCurve();
    void changeMidlineColor();                          //更改车道曲线的颜色
    void generateCurveDone();                           //完成车道曲线的生成
    void generateCurveDone_elect();
    void selectToNextLine();                            //开始编辑下一条车道线
    void saveSingleLine();
    void saveSingleLine_elect();
    void saveMutiLine();

    /**轨道点生成**/
    vector<Vector3d> sort_points(vector<Vector3d> points);//生成有序点链
    void generateSamplePointLine();                          //自动生成左轨点
    void leftTrailPtOptmize();                               //左轨点优化
    void generatePoints_right();                              //自动生成右轨点
    void rightTrailPtOptmize();                              //右轨点优化
    /**************/

    /*横断面生成模块*/
    void dataSample();//数据简化
    void openExistingProject();//读入已有项目
    void inputCenterLine(); //输入轨道中线
    void inputStakePoint(); //输入桩点
    void generateSection(); //生成横断面
    vector<QVector3D> generateSingleSection(int stakeID,double left,double right);//生成单个横断面
    void doSelectedSections();//处理选中的横断面
    /****************/
    void generateVerticalSection();//生成纵断面

    void callBack_seedPointSelect(Eigen::Vector3f& point);
    void callBack_addSamplePoint(Eigen::Vector3f& point);
    void callBack_deletePolygonSelect(vector<Point>& polygon);
    void callBack_switchPolygonSelect(vector<Point>& polygon);
    //void getKeyPointsFromProfile(pcl::PointCloud<pcl::PointXYZ>& cloud, Eigen::Vector3f& center_pt, Eigen::Vector3f& normal, vector<key_point>& key_pt);

Q_SIGNALS:
    void viewfinish(pcl::PointCloud<pcl::PointXYZI>& cloud, int p);
    //void finishedT(PointCloudT& cloud);
    void trackView();
    void changeViewfinish(pcl::PointCloud<pcl::PointXYZI>& cloud, string name);

    void getClickPoints();
    void updatedShowKeyPoints(int k, pcl::PointCloud<pcl::PointXYZRGBA>& cloud);
    //纵断面特征点





public:
    void computeKeyPoints();
    void getKeyPointsFromProfile(pcl::PointCloud<pcl::PointXYZ>& cloud, Eigen::Vector3f& center_pt, Eigen::Vector3f& normal, vector<key_point>& key_pt, pcl::PointCloud<pcl::PointXYZ>& keyCloud);
    void updatedKeyPoints();
    void updatedKeyPoints_(pcl::PointCloud<pcl::PointXYZRGBA>& cloud1, int kk);
    float calculatePointCloud(pcl::PointCloud<pcl::PointXYZ>::Ptr& input_cloud_ry, Eigen::Vector4f& ptc, float& RotateAng, pcl::PointXYZ& centerPt_ry);
    float Nsigma = 1;
    float curvature_threshold = 1;

    vector<pcl::PointCloud<pcl::PointXYZ>> sectionKeyCloud_vec;



    void drawCircle(pcl::PointXYZ& centerPoint, float& R, int keypoint_id);
    //void drawCircle_temp(pcl::PointXYZ& centerPoint, float& R, QString temp_cirle);



    //选点
    trainSemanticPoints* pk_point = nullptr;
    void pkPoint();

    

    // 进度条内容
 Q_SIGNALS:
        void processing();

protected slots:
            void onProcessing();
            void onCanceled();
public slots: 
            void method_callback(int method);
            void left_right_callback(int LR);
            void comboBox_3_idexChanged_CCB(int curindex);
            void comboBox_4_idexChanged_CCB(int curindex);
            void comboBox_5_idexChanged_CCB(int curindex);
			void comboBox_6_idexChanged_CCB(int curindex);
            void distance_textChanged_CCB(QString Text);
            void sectionStep_2_textChanged_CCB(QString Text);
            void sectionStep_textChanged_CCB(QString Text);
            void sectionLong_textChanged_CCB(QString Text);
            void sectionLong_2_textChanged_CCB(QString Text);
            void sectionWidth_textChanged_CCB(QString Text);
            void lineEdit_textChanged_CCB(QString Text);
            void lineEdit_2_textChanged_CCB(QString Text);
private:
    class QProgressDialog* mDialog = nullptr;
};



class WorktrainStation0 : public ProgressWorker {
    Q_OBJECT
protected:
    void run() override;
public:


public:
    trainStation_* trainStation;


    MyCloud cloud; // 读入点云    


};




class WorktrainStation1 : public ProgressWorker {
    Q_OBJECT
protected:
    void run() override;
public:
    void getCloud(pcl::PointCloud<pcl::PointXYZI>& cd) {
        pcl::copyPointCloud(cloud, cd);
    };
public:
    trainStation_* trainStation;

    pcl::PointCloud<pcl::PointXYZI> cloud; // 读入初始点云
    
    int propertyValue;
    float r;
    vector<float> intensity; // 读入初始点云强度值
    vector<float> normal_ang;
};


class WorktrainStation2 : public ProgressWorker {
    Q_OBJECT
protected:
    void run() override;
public:
  
    void plane_grow(PointCloudT cloudrgb, pcl::PointCloud<pcl::Normal> normal, pcl::search::KdTree<PointT>::Ptr tree,vector<vector<int>> & cluster);
    void facade_grow();
    void property_grow();
private:
    float meanDistribution(vector<float>& np, float& radio);
    float meanDistribution(vector<float>& nnp, vector<int>& idx, float& radio);
public:
    trainStation_* trainStation;

   
    PointCloudT cloud; // 读入点云    
    pcl::PointCloud<pcl::Normal> normal;
    
    pcl::PointCloud<pcl::PointXYZI> cloud_select_intensity;
    pcl::PointCloud<pcl::PointXYZI> cloud_rest_intensity;

    pcl::PointCloud<pcl::PointXYZ> selectPoints;
   
    PointCloudT outCloud;
    int growType;
    bool inver;
};


class WorktrainStation3 : public ProgressWorker {
    Q_OBJECT
protected:
    void run() override;
public:

    
public:
    trainStation_* trainStation;


    pcl::PointCloud<pcl::PointXYZI> cloud_return; // 读入点云    
    

};


class WorktrainStation4 : public ProgressWorker {
    Q_OBJECT
protected:
    void run() override;
public:


public:
    trainStation_* trainStation;


    pcl::PointCloud<pcl::PointXYZI> cloud_return; // 读入点云    


};

class railwayAlignmentsParExtractProgress : public ProgressWorker {
	Q_OBJECT
protected:
	void run() override;
public:
	railwayAlignmentsParExtractProgress(trainStation_* trainStation);
signals:
	void progress(int p, const char* msg);

public:
	void startWork();
	void getTrainPoints(vector<Vector3d>& left_train_sample, vector<Vector3d>& right_train_sample);
	vector<Vector3d> m_left_train_sample;
	vector<Vector3d> m_right_train_sample;
	trainStation_* m_trainStation;
	pcl::PointCloud<pcl::PointXYZI> cloud_return;
};//提取轨道线形参数

class ReRailwayAlignmentsParExtractProgress : public ProgressWorker {
	Q_OBJECT
protected:
	void run() override;
public:
	ReRailwayAlignmentsParExtractProgress(trainStation_* trainStation);
signals:
	void progress(int p, const char* msg);
public:
	void startWork();
	void getTrainPoints(vector<Vector3d>& left_train_sample, vector<Vector3d>& right_train_sample);
	void getSegmentsEndPoints(vector<vector<Vector3d>> segmentsEndPoints);
	void getStakeIdDistance(vector<Vector3d> stakeIdDistance);
	vector<Vector3d> m_left_train_sample;
	vector<Vector3d> m_right_train_sample;
	trainStation_* m_trainStation;
	vector<vector<Vector3d>> m_segmentsEndPoints;
	vector<Vector3d> m_stakeIdDistance;
	pcl::PointCloud<pcl::PointXYZI> cloud_return; // 读入点云    
};//重新提取轨道线形参数


#endif // TRAINSTATION__H
