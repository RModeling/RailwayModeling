#include "trainStation_.h"
#include "ui_trainstation_.h"

#include <qmessagebox.h>
#include <math.h>

#include <QMessageBox>
#include <QColorDialog>
#include <QFileDialog>
#include "SuperVoxel\superVoxel_.h"
#include "mlhighway.h"
#include "ColorBar.h"
#include <pcl/sample_consensus/ransac.h>
#include <pcl/sample_consensus/sac_model_line.h> 

#include <pcl/keypoints/sift_keypoint.h>
#include <pcl/keypoints/harris_3d.h>
#include <ActiveQt/QAxObject>
#include <QtCore/qstandardpaths.h>
#define PI 3.1415926535;

namespace pcl
{
    template<>
    struct SIFTKeypointFieldSelector<PointXYZ>
    {
        inline float
            operator () (const PointXYZ& p) const
        {
            return p.z;
        }
    };
}

trainStation_::trainStation_(RenderWidget *parent)
    : QDialog(parent)
    , ui(new Ui::trainStation_)
{
    ui->setupUi(this);
    this->renderWidget_ = parent;
    ui->groupBox_3->hide();

    /*既有线中线提取按钮*/
    ui->selectSeedPointsBtn->setEnabled(false);
    ui->insertPointBtn->setEnabled(false);
    ui->byhandsBtn->setEnabled(false);
    ui->conformBtn_1->setEnabled(false);
    ui->segmentBtn_2Btn->setEnabled(false);
    ui->BackBtn->setEnabled(false);
    ui->conformBtn_2->setEnabled(false);
    ui->insertPointBtn_6->setEnabled(false);
    ui->insertPointBtn_7->setEnabled(false);
    ui->insertPointBtn_5->setEnabled(false);
    ui->pushButton_8->setEnabled(false);
    ui->insertPointBtn_2->setEnabled(false);
    /*ui->insertPointBtn_3->setEnabled(false);*/
    ui->insertPointBtn_4->setEnabled(false);
    /*******************/

    /*既有线横断面提取按钮*/
    ui->openFile->setEnabled(false);
    ui->openFile_2->setEnabled(false);
    ui->generateSection1_2->setEnabled(false);
    ui->generateSection1->setEnabled(false);
    ui->pushButton_3->setEnabled(false);
    ui->pushButton->setEnabled(false);
    ui->pushButton_9->setEnabled(false);
    ui->pushButton_7->setEnabled(false);
    ui->pushButton_6->setEnabled(false);
    ui->pushButton_5->setEnabled(false);
    ui->pushButton_4->setEnabled(false);
    ui->pushButton_2->setEnabled(false);
    ui->pushButton_10->setEnabled(false);
    /*******************/

	railwayThread = new railwayAlignmentsParExtractProgress(this);
	ReRailwayThread = new ReRailwayAlignmentsParExtractProgress(this);
	dlg = new WidgetProgress(this);
    
	connect(railwayThread, &railwayAlignmentsParExtractProgress::progress, this, &trainStation_::updateRailwayAlignmentsExtractProgress);
    
    connect(ui->checkBtn, &QPushButton::clicked, this, &trainStation_::viewCloud);
    connect(ui->cutBtn, &QPushButton::clicked, this, &trainStation_::viewCloud_cut);
    connect(ui->invCutBtn, &QPushButton::clicked, this, &trainStation_::viewCloud_cut_inver);
    connect(ui->segmentBtn, &QPushButton::clicked, this, &trainStation_::selectPoints_polygonMode);
    connect(ui->pointSelectBtn, &QPushButton::clicked, this, &trainStation_::selectPoints_pointMode);
    connect(ui->cutBtn_2, &QPushButton::clicked, this, &trainStation_::segment);
    connect(ui->cutBtn_3, &QPushButton::clicked, this, &trainStation_::segment_by_property);
 
    connect(ui->InPutDataBtn, &QPushButton::clicked, this, &trainStation_::InputData);
    connect(ui->selectSeedPointsBtn, &QPushButton::clicked, this, &trainStation_::selectSeed);

    connect(ui->byhandsBtn, &QPushButton::clicked, this, &trainStation_::addSamplePoint);//手工添加轨道采样点
    connect(ui->conformBtn_1, &QPushButton::clicked, this, &trainStation_::generateSamplePointDone);//保存手工添加轨道采样点
    connect(ui->segmentBtn_2Btn, &QPushButton::clicked, this, &trainStation_::selectOffsetPoints_polygonMode);//选择屏幕多边形
   

    connect(ui->BackBtn, &QPushButton::clicked, this, &trainStation_::deleteOffsetPointsUndo);
    connect(ui->conformBtn_2, &QPushButton::clicked, this, &trainStation_::deleteOffsetPointsDone);
    
    connect(ui->midLineBtn, &QPushButton::clicked, this, &trainStation_::getMidLineTrack);//获取轨道中线
    connect(ui->NoiceBtn, &QPushButton::clicked, this, &trainStation_::moveOutNoice);
    connect(ui->insertPointBtn, &QPushButton::clicked, this, &trainStation_::intersetEdit);//原为 生成轨道线密集点云，后改为 生成轨道中心点
    connect(ui->insertPointBtn_2, &QPushButton::clicked, this, &trainStation_::save_trail_centerPt);//保存轨道点为文本或excel
    connect(ui->insertPointBtn_3, &QPushButton::clicked, this, &trainStation_::railwayAlignmentsExtract);//基于轨道采样点恢复铁路设计线形
    connect(ui->insertPointBtn_4, &QPushButton::clicked, this, &trainStation_::clearRail);//清空按钮
    connect(ui->insertPointBtn_8, &QPushButton::clicked, this, &trainStation_::doNextRail);//编辑下一条按钮
    connect(ui->insertPointBtn_9, &QPushButton::clicked, this, &trainStation_::saveSwitchCenterPoints);//保存岔心点
    connect(ui->returnBtn, &QPushButton::clicked, this, &trainStation_::insertUndo);//轨道采样点分割
    connect(ui->toLineBtn, &QPushButton::clicked, this, &trainStation_::showCurve);//拟合并输出显示矢量格式轨道线
    connect(ui->changeMidlineColorBtn, &QPushButton::clicked, this, &trainStation_::changeMidlineColor);
    connect(ui->conformBtn_3, &QPushButton::clicked, this, &trainStation_::generateCurveDone);
    connect(ui->outputSelectBtn, &QPushButton::clicked, this, &trainStation_::saveSingleLine);
    connect(ui->outPutAllBtn, &QPushButton::clicked, this, &trainStation_::saveMutiLine);
    connect(ui->parallel_Btn, &QPushButton::clicked, this, &trainStation_::get_parallel_track);//复制平行线
    
    connect(ui->InPutDataBtn_2, &QPushButton::clicked, this, &trainStation_::InputData);
    connect(ui->selectSeedPointsBtn2, &QPushButton::clicked, this, &trainStation_::selectSeed);
    connect(ui->generatePointsBtn2, &QPushButton::clicked, this, &trainStation_::generateSamplePointLine_elect);
    connect(ui->byhandsBtn2, &QPushButton::clicked, this, &trainStation_::addSamplePoint);
    connect(ui->conformBtn_11, &QPushButton::clicked, this, &trainStation_::generateSamplePointDone);
    connect(ui->segmentBtn_2Btn_2, &QPushButton::clicked, this, &trainStation_::selectOffsetPoints_polygonMode);//删除多边形内选中的点
    connect(ui->conformBtn_22, &QPushButton::clicked, this, &trainStation_::deleteOffsetPointsDone);
    connect(ui->insertPointBtn2, &QPushButton::clicked, this, &trainStation_::intersetEdit);
    connect(ui->returnBtn2, &QPushButton::clicked, this, &trainStation_::insertUndo);
    connect(ui->toLineBtn2, &QPushButton::clicked, this, &trainStation_::showCurve);
    connect(ui->changeMidlineColorBtn2, &QPushButton::clicked, this, &trainStation_::changeMidlineColor);
    connect(ui->conformBtn_33, &QPushButton::clicked, this, &trainStation_::generateCurveDone_elect);
    connect(ui->goNextBtn2, &QPushButton::clicked, this, &trainStation_::selectToNextLine);
    connect(ui->outputSelectBtn2, &QPushButton::clicked, this, &trainStation_::saveSingleLine);
    connect(ui->outPutAllBtn2, &QPushButton::clicked, this, &trainStation_::saveMutiLine);



    /***********************************里程设置*******************************/
    connect(ui->insertPointBtn_6, &QPushButton::clicked, this, &trainStation_::generate_distance_id);//设置里程
    connect(ui->insertPointBtn_7, &QPushButton::clicked, this, &trainStation_::update_distance);//设置断链
    connect(ui->insertPointBtn_5, &QPushButton::clicked, this, &trainStation_::show_index);//显示里程
    connect(ui->pushButton_8, &QPushButton::clicked, this, &trainStation_::dis_local);//里程定位
    /**************************************************************************/
    
    /***********************************横断面功能模块*******************************/
    connect(ui->pushButton_16, &QPushButton::clicked, this, &trainStation_::dataSample);//简化数据
    connect(ui->pushButton_17, &QPushButton::clicked, this, &trainStation_::openExistingProject);//读入已有项目
    connect(ui->openFile, &QPushButton::clicked, this, &trainStation_::inputCenterLine);//导入中线文件
    connect(ui->openFile_2, &QPushButton::clicked, this, &trainStation_::inputStakePoint);//导入断面里程
    connect(ui->generateSection1, &QPushButton::clicked, this, &trainStation_::generateSection);//截取横断面
    connect(ui->pushButton_3, &QPushButton::clicked, this, &trainStation_::add_section);
    connect(ui->pushButton, &QPushButton::clicked, this, &trainStation_::updatedKeyPoints);
    connect(ui->pushButton_4, &QPushButton::clicked, this, &trainStation_::beginEdit);
    connect(ui->pushButton_2, &QPushButton::clicked, this, &trainStation_::save_Property_label);
    connect(ui->pushButton_5, &QPushButton::clicked, this, &trainStation_::begin_add);
	connect(ui->pushButton_6, &QPushButton::clicked, this, &trainStation_::doSelectedSections);//处理选中的部分横断面
    connect(ui->pushButton_7, &QPushButton::clicked, this, &trainStation_::read_img);
    connect(ui->generateSection1_2, &QPushButton::clicked, this, &trainStation_::generateVerticalSection);//截取纵断面
    connect(ui->pushButton_10, &QPushButton::clicked, this, &trainStation_::clearSection);//清除上一个断面信息
    /********************************************************************************/

    /*****************************************岔心提取*******************************/
    connect(ui->segmentBtn_2Btn_3, &QPushButton::clicked, this, &trainStation_::selectSwitch_polygonMode);//选择道岔所在区域
    /********************************************************************************/

    connect(ui->pushButton_9, &QPushButton::clicked, this, &trainStation_::pkPoint);//三维特征点选取功能

    connect(this, &trainStation_::processing, this, &trainStation_::onProcessing);
 }

trainStation_::~trainStation_()
{
    delete ui;
}
 
void trainStation_::readDom()
{
    QString filePath = QFileDialog::getOpenFileName(
        this, tr("open"),         // 指定弹窗标题
        "./Data/",                        // 指定文件路径
        tr("*.tif"));                     // 指定读取的文件类型
    std::string f = filePath.toStdString();

    if (filePath.isEmpty()) return;

    GDALAllRegister();
    // Open the TIFF file
    const char* imagePath = f.c_str();
    this->dialog = new show_img(filePath);
    this->dialog->hasImg = true;

    /*   pcl::PointCloud<pcl::PointXYZ> pc;
       pcl::PointXYZ p(mycloud.cloud->points[10000].x, mycloud.cloud->points[10000].y, mycloud.cloud->points[10000].z);
       pc.points.push_back(p);*/

       //renderWidget_->addPoints(pc.makeShared(),"1",255,128,51,10);
       //dialog->drawEmptyRectAt(p.x + mycloud.offset.x(), p.y + mycloud.offset.y(), 100,100);
    if (dialog != nullptr && dialog->hasImg)
    {
        dialog->drawrCenterPointsLine(points, label_img);
        dialog->drawRegionLine(center_region);
        dialog->imageCropping(regionCenterPt[0], regionCenterPt[1]);//图像裁剪

        QString dir = QApplication::applicationDirPath() + "/shibie";
        QString dir_neg = QDir::toNativeSeparators(dir);
        QString exename = QDir(dir_neg).filePath("jizai_chaxin/chaxin/chaxin.exe");
        exename= QDir::toNativeSeparators(exename);

        QString raw_data_file = "--source=" + QDir(dir_neg).filePath("jizai_chaxin/chaxin/chaxin.png");
        QString data_neg = QDir::toNativeSeparators(raw_data_file);

        QStringList arguments;
        arguments.append(raw_data_file);

        QProcess* process = new QProcess(this);
        process->start(exename, arguments);
        process->waitForFinished(-1);

        /**********************读取两个文件像素坐标和参数********************/
        QString fileName = QDir(dir_neg).filePath("jizai_chaxin/chaxin/para.txt");
        std::string f = fileName.toStdString();
        ifstream inf;     //用ifstream类定义输入对象
        string line, s;
        inf.open(f);  //注意输出流要先打开文件！！！
        vector<vector<double>> points1;
        while (getline(inf, line)) //获取一行内容
        {
            istringstream stream(line);
            int i = 0;
            vector<double> p;
            while (stream >> s)
            {
                double id = stod(s);
                p.push_back(id);
                i++;
            }
            points1.push_back(p);
            p.clear();
        }
        inf.close();


        QString fileName2 = QDir(dir_neg).filePath("jizai_chaxin/chaxin/chaxin.txt");
        std::string f2 = fileName2.toStdString();
        ifstream inf2;     //用ifstream类定义输入对象
        string line2, s2;
        inf2.open(f2);  //注意输出流要先打开文件！！！

        vector<vector<double>> points2;

        while (getline(inf2, line2)) //获取一行内容
        {
            istringstream stream(line2);
            int i = 0;
            vector<double> p;
            while (stream >> s)
            {
                double id = stod(s);
                p.push_back(id);
                i++;
            }
            points2.push_back(p);
            p.clear();
        }
        inf2.close();


        Vector3d chaxin2d;
        Vector3d or_para;
        Vector3d pixe;


        if (points2.size() > 0)
        {
            chaxin2d[0] = points2[0][0];
            chaxin2d[1] = points2[0][1];
            or_para[0]= points1[0][0];
            or_para[1] = points1[0][1];
            pixe[0] = points1[0][2];
            pixe[1] = points1[0][3];

            chaxin2d[0] = or_para[0] + chaxin2d[0] * pixe[0];
            chaxin2d[1] = or_para[1] + chaxin2d[1] * pixe[1];

            crossCenterPtExtracting(chaxin2d[0], chaxin2d[1]);
        }
        else
        {
            QMessageBox::information(NULL, "", "请人工识别轨缝！");
        }

    }
    points.clear();

    this->dialog->show();

    if (dialog != nullptr && dialog->hasImg)
    {
        connect(dialog, &show_img::img_pick, this, &trainStation_::crossCenterPtExtracting);
    }
}

void trainStation_::crossCenterPtExtracting(double x, double y)//提取岔心点
{
    cout << "x:" << x << "y:" << y << endl;
    pcl::PointXYZ using_point;
    using_point.x = x - mycloud.offset.x();
    using_point.y = y - mycloud.offset.y();
    using_point.z = 0;
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);

    cloud->points.resize(trainCenterPt_image.size());

    for (int i = 0; i < trainCenterPt_image.size(); i++)
    {
        cloud->points[i].x = trainCenterPt_image[i][2][0];
        cloud->points[i].y = trainCenterPt_image[i][2][1];
        cloud->points[i].z = 0;
    }

    pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
    std::vector<int> ptIdxByKNN(1);      //存储查询点近邻索引
    std::vector<float> ptKNN(1); 		 //存储近邻点对应距离平方
    kdtree.setInputCloud(cloud);//设置搜索空间
    int n = kdtree.nearestKSearch(using_point, 1, ptIdxByKNN, ptKNN);

    Vector3d point;//轨缝处点
    point[0] = trainCenterPt_image[ptIdxByKNN[0]][2][0];
    point[1] = trainCenterPt_image[ptIdxByKNN[0]][2][1];
    point[2] = trainCenterPt_image[ptIdxByKNN[0]][2][2];

    PointCloudT::Ptr cloud_line(new PointCloudT);
    cloud_line->resize(1000);
    for (int i = 0; i < 1000; i++)
    {
        int index = ptIdxByKNN[0] - i;
        cloud_line->points[i].x = trainCenterPt_image[index][2][0];
        cloud_line->points[i].y = trainCenterPt_image[index][2][1];
        cloud_line->points[i].z = trainCenterPt_image[index][2][2];
    }

    pcl::SampleConsensusModelLine<PointT>::Ptr model_line(new pcl::SampleConsensusModelLine<PointT>(cloud_line));	//指定拟合点云与几何模型
    pcl::RandomSampleConsensus<PointT> ransac(model_line);	//创建随机采样一致性对象
    ransac.setDistanceThreshold(0.02);	//内点到模型的最大距离
    ransac.setMaxIterations(10000);		//最大迭代次数
    ransac.computeModel();				//执行RANSAC空间直线拟合

   // 模型参数
    Eigen::VectorXf coefficient;
    ransac.getModelCoefficients(coefficient);
    cout << "   (x - " << coefficient[0] << ") / " << coefficient[3]
        << " = (y - " << coefficient[1] << ") / " << coefficient[4]
        << " = (z - " << coefficient[2] << ") / " << coefficient[5]
        << endl;

    coefficient[0] = coefficient[3];
    coefficient[1] = coefficient[4];
    coefficient[2] = coefficient[5];

    Vector3d normal_line;
    int id = ptIdxByKNN[0] - 100;

    cout << trainCenterPt_image[ptIdxByKNN[0]][2][0] << " " << trainCenterPt_image[id][2][1] << " " << trainCenterPt_image[ptIdxByKNN[0]][2][2] << endl;
    cout << trainCenterPt_image[id][2][0] << " " << trainCenterPt_image[id][2][1] << " " << trainCenterPt_image[id][2][2] << endl;
    normal_line[0] = -trainCenterPt_image[ptIdxByKNN[0]][2][0] + trainCenterPt_image[id][2][0];
    normal_line[1] = -trainCenterPt_image[ptIdxByKNN[0]][2][1] + trainCenterPt_image[id][2][1];
    normal_line[2] = -trainCenterPt_image[ptIdxByKNN[0]][2][2] + trainCenterPt_image[id][2][2];

    cout << normal_line[0] << " " << normal_line[1] << " " << normal_line[2] << endl;
    cout << coefficient[0] << " " << coefficient[1] << " " << coefficient[2] << endl;

    double direction_flag = coefficient[0] * normal_line[0] + coefficient[1] * normal_line[1];

    cout << direction_flag << endl;

    if (direction_flag < 0)
    {
        coefficient[0] = -coefficient[0];
        coefficient[1] = -coefficient[1];
        coefficient[2] = -coefficient[2];
    }

    cout << coefficient[0] << " " << coefficient[1] << " " << coefficient[2] << endl;

    Vector3d normal_fit;
    normal_fit[0] = coefficient[0] / sqrt(coefficient[0] * coefficient[0] + coefficient[1] * coefficient[1] + coefficient[2] * coefficient[2]);
    normal_fit[1] = coefficient[1] / sqrt(coefficient[0] * coefficient[0] + coefficient[1] * coefficient[1] + coefficient[2] * coefficient[2]);
    normal_fit[2] = coefficient[2] / sqrt(coefficient[0] * coefficient[0] + coefficient[1] * coefficient[1] + coefficient[2] * coefficient[2]);

    double parameter = 0;
    bool ok;
    QString text = QInputDialog::getText(this, tr("参数设置"), tr("请输入岔心测量参数："), QLineEdit::Normal, QString::number(0), &ok);
    if (ok)
    {
        parameter = text.toDouble();
    }
    else
    {
        return;
    }

    Vector3d crossCenterPt;
    crossCenterPt[0] = point[0] + parameter * normal_fit[0];
    crossCenterPt[1] = point[1] + parameter * normal_fit[1];
    crossCenterPt[2] = point[2] + parameter * normal_fit[2];

    pcl::PointXYZ cen, end;
    cen.x = point[0];
    cen.y = point[1];
    cen.z = point[2];
    end.x = crossCenterPt[0];
    end.y = crossCenterPt[1];
    end.z = crossCenterPt[2];
    pcl::PointCloud<pcl::PointXYZ>::Ptr cen_end(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr cen_clouds(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr end_clouds(new pcl::PointCloud<pcl::PointXYZ>);
    cen_clouds->push_back(cen);
    end_clouds->push_back(end);

    cen_end->push_back(cen);
    cen_end->push_back(end);

    renderWidget_->addPoints(cen_clouds, "CEN", 255, 192, 203, 10);
    renderWidget_->addPoints(end_clouds, "END", 255, 192, 203, 10);
    renderWidget_->addLines(cen_end, "crossCenterPt", 255, 255, 0, 5);

    vector<vector<vector<double>>> crossPts;
    vector<double> cen_p, end_p, guifeng;
    cen_p.push_back(cen.x + mycloud.offset.x());
    cen_p.push_back(cen.y + mycloud.offset.y());
    cen_p.push_back(cen.z + mycloud.offset.z());

    end_p.push_back(end.x + mycloud.offset.x());
    end_p.push_back(end.y + mycloud.offset.y());
    end_p.push_back(end.z + mycloud.offset.z());

    guifeng.push_back(x);
    guifeng.push_back(y);
    guifeng.push_back(end.z + mycloud.offset.z());

    vector<vector<double>> cross_cen_end;
    cross_cen_end.push_back(cen_p);
    cross_cen_end.push_back(end_p);
    cross_cen_end.push_back(guifeng);

    crossPts.push_back(cross_cen_end);

    dialog->drawrCrossPointsLine(crossPts);
}

void trainStation_::getComBox_5and6currentIndex(int index1,int index2)
{
    comboBox_5_currentIndex= index1;
    comboBox_6_currentIndex = index2;
}

int trainStation_::getmycloudsize()
{
    return mycloud.cloud->points.size();
}

void trainStation_::onProcessing()
{
    mDialog->setMinimum(0);
    mDialog->setMaximum(0);
    mDialog->show();

    qApp->processEvents();
}
void trainStation_::onCanceled()
{
    delete mDialog;
    mDialog = nullptr;
}

void trainStation_::viewCloud()
{
    emit checkEditClouds();
    if (mycloud.cloud->points.size() < 1)
    {
        QMessageBox::information(this, tr("Error"), tr("no points are selected."));
        return;
    }

    QButtonGroup* Multi = new QButtonGroup(this);
    Multi->setExclusive(true);
    Multi->addButton(ui->intensityBtn);
    Multi->addButton(ui->angleBtn);
    Multi->addButton(ui->LinearBtn);

    int p = 0;
    if (ui->intensityBtn->isChecked())
    {
        p = 1;
    }
    else if (ui->angleBtn->isChecked())
    {
        p = 2;
    }
    else if (ui->LinearBtn->isChecked())
    {
        p = 3;
    }
    else
    {
        QMessageBox::information(this, tr("Error"), tr("choose one mode"));
        return;
    }

    WorktrainStation1* woker = new WorktrainStation1;
    woker->propertyValue = p;
    woker->r = (ui->r_Edit->text()).toFloat();
    pcl::copyPointCloud(*mycloud.cloud, woker->cloud);
    woker->intensity = mycloud.intensity;
    woker->normal_ang = mycloud.normal_ang;

    woker->trainStation = this;
    WidgetProgress dlg(this);
    dlg.set_timeBuff(900);
    dlg.set_work(woker);
    dlg.exec();
    woker->getCloud(cloud_return);

    emit viewfinish(cloud_return, p); //这里不去覆盖原始点云，避免激光强度值的丢失。
}
/// <summary>
/// 轨道场景属性模块 
/// </summary>
void trainStation_::viewCloud_cut()
{
    emit checkEditClouds();

    float MaxValue = (ui->maxValue->text()).toFloat();
    float MinValue = (ui->minValue->text()).toFloat();

    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_int(new pcl::PointCloud<pcl::PointXYZI>);
    //pcl::copyPointCloud(*mycloud.cloud, *cloud_int);

     
   // vector<int> id;

    for (int i = 0; i < mycloud.intensity.size(); i++)
    {
       // if (cloud_int->points[i].intensity >= MinValue && cloud_int->points[i].intensity <= MaxValue)
        if(mycloud.intensity[i] >= MinValue && mycloud.intensity[i] <= MaxValue)
        {
            pcl::PointXYZI pt;
            pt.x = mycloud.cloud->points[i].x, pt.y = mycloud.cloud->points[i].y, pt.z = mycloud.cloud->points[i].z;
            pt.intensity = mycloud.intensity[i];
            cloud_int->points.emplace_back(pt);
        }
    }
    //pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_fliter(new pcl::PointCloud<pcl::PointXYZI>);
    //pcl::copyPointCloud(*cloud_int, id, *cloud_fliter);


    //std::shared_ptr<PointCloud> pcd(new PointCloud);
    //pcd->name = MyTool::toQString(mycloud.cloudId);
    ////pcdName = mycloud_vec[cloud_id].cloudId;
    //renderWidget_->removePointCloud(MyTool::toQString(mycloud.cloudId));
    //MyTool::convertToOpenGLCloudXYZI(*cloud_fliter, *pcd);
    //renderWidget_->addPointCloud(pcd);
    //pcl::copyPointCloud(*cloud_fliter, cloud_return);
    int p = 5;
    emit viewfinish(*cloud_int, p);
}
void trainStation_::viewCloud_cut_inver()
{

    emit checkEditClouds();

    float MaxValue = (ui->maxValue->text()).toFloat();
    float MinValue = (ui->minValue->text()).toFloat();

    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_int(new pcl::PointCloud<pcl::PointXYZI>);
    //pcl::copyPointCloud(cloud_return, *cloud_int);

   //vector<int> id;

    for (int i = 0; i < mycloud.intensity.size(); i++)
    {
       // if (cloud_int->points[i].intensity < MinValue || cloud_int->points[i].intensity > MaxValue)
        if (mycloud.intensity[i] < MinValue || mycloud.intensity[i] > MaxValue)
        {
            pcl::PointXYZI pt;
            pt.x = mycloud.cloud->points[i].x, pt.y = mycloud.cloud->points[i].y, pt.z = mycloud.cloud->points[i].z;
            pt.intensity = mycloud.intensity[i];
            cloud_int->points.emplace_back(pt);
        }
    }
    //pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_fliter(new pcl::PointCloud<pcl::PointXYZI>);
   // pcl::copyPointCloud(*cloud_int, id, *cloud_fliter);


    //std::shared_ptr<PointCloud> pcd(new PointCloud);
    //pcd->name = MyTool::toQString(mycloud.cloudId);
    ////pcdName = mycloud_vec[cloud_id].cloudId;
    //renderWidget_->removePointCloud(MyTool::toQString(mycloud.cloudId));
    //MyTool::convertToOpenGLCloudXYZI(*cloud_fliter, *pcd);
    //renderWidget_->addPointCloud(pcd);
    //pcl::copyPointCloud(*cloud_fliter, cloud_return);

    emit viewfinish(*cloud_int, 5);
}

void trainStation_::selectPoints_pointMode()
{
    if (cloud_return.points.size() == 0)
    {
        pcl::copyPointCloud(*mycloud.cloud, cloud_return);
    }
    selectPickPoints.reset(new pcl::PointCloud<pcl::PointXYZ>);
    this->disconnect(viewerEvent_callback);
    renderWidget_->toolManager->changeTool(PickPointTool);
    viewerEvent_callback = connect(renderWidget_->toolPick.get(), &ToolPick::pickPointCallback, this, &trainStation_::pointSelect_callback, Qt::UniqueConnection);

}

void trainStation_::pointSelect_callback(Eigen::Vector3f& worldPoint)
{
    pcl::PointXYZ using_point;
    using_point.x = worldPoint[0];
    using_point.y = worldPoint[1];
    using_point.z = worldPoint[2];

    selectPickPoints->points.emplace_back(using_point);
    renderWidget_->removeShape("clicked_points");
    renderWidget_->addPoints(selectPickPoints, "clicked_points", 255, 85, 255, 6);

}

void trainStation_::selectPoints_polygonMode()
{
    rectangleORpolygon.clear();
    vector<Point>().swap(rectangleORpolygon);
    if (cloud_return.points.size() == 0)
    {
        pcl::copyPointCloud(*mycloud.cloud, cloud_return);
    }
    this->disconnect(viewerEvent_callback);
    renderWidget_->toolManager->changeTool(DrawPolygonTool);
   
    viewerEvent_callback = connect(renderWidget_->toolDrawPolygon.get(), &ToolDrawPolygon::drawPolygonCallback, this, &trainStation_::polygonSelect_callback, Qt::UniqueConnection);
}

void trainStation_::polygonSelect_callback(vector<Point>& polygon)
{
    this->rectangleORpolygon = polygon;
}

void trainStation_::selectPointsClouds_polygon(PointCloudT & outCloud)
{
        PointCloudT::Ptr cloudIn_Prj(new PointCloudT);
        PointCloudT::Ptr rectangleOrPolygon_Prj(new PointCloudT);
        cloudIn_Prj->resize(cloud_return.points.size());
        rectangleOrPolygon_Prj->resize(rectangleORpolygon.size());


#pragma omp parallel for
        for (int i = 0; i < cloud_return.points.size(); i++)
        {
            PointT pt;
            pt.x = cloud_return.points[i].x, pt.y = cloud_return.points[i].y, pt.z = cloud_return.points[i].z;
            Eigen::Vector2f window_cord;
            window_cord = renderWidget_->camera->convert_3dTo2d(Eigen::Vector3f(pt.x, pt.y, pt.z));
            //camera1.cvtWindowCoordinates(pt, window_cord, proj * view);

            PointT pt_trans;
            pt_trans.x = window_cord.x();
            pt_trans.y = window_cord.y();

            cloudIn_Prj->points[i] = pt_trans;
        }

       


        double* PloyXarr = new double[rectangleORpolygon.size()];
        double* PloyYarr = new double[rectangleORpolygon.size()];
        for (int i = 0; i < rectangleORpolygon.size(); i++)
        {
            PloyXarr[i] = rectangleORpolygon[i].x;
            PloyYarr[i] = rectangleORpolygon[i].y;
        }


        std::vector<int> checkEveryPoint;
        checkEveryPoint.resize(cloudIn_Prj->points.size());

#pragma omp parallel for
        for (int i = 0; i < cloudIn_Prj->points.size(); i++)
        {
            checkEveryPoint[i] = MyTool::inOrNot1n(rectangleORpolygon.size(), PloyXarr, PloyYarr, cloudIn_Prj->points[i].x, cloudIn_Prj->points[i].y);

        }
        //inside_points.reset(new PointCloudT);
        inside_points_id.clear();
        vector<int>().swap(inside_points_id);
        vector<int> outside_id;
        for (int i = 0; i < checkEveryPoint.size(); i++)
        {
            int ret = checkEveryPoint[i];
            if (1 == ret)
            {
                inside_points_id.emplace_back(i);
            }
            else
            {
                outside_id.emplace_back(i);
            }

        }
        pcl::copyPointCloud(cloud_return, inside_points_id, outCloud);
        restPointCloud.clear();

        pcl::copyPointCloud(cloud_return, outside_id, restPointCloud);
}

void  trainStation_::selectPointsClouds_fromPolyon_withIntensity(pcl::PointCloud<pcl::PointXYZI> & outCloud)
{
    pcl::PointCloud<pcl::PointXYZI>::Ptr cloudIn_Prj(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::PointCloud<pcl::PointXYZI>::Ptr rectangleOrPolygon_Prj(new pcl::PointCloud<pcl::PointXYZI>);
    cloudIn_Prj->resize(cloud_return.points.size());
    rectangleOrPolygon_Prj->resize(rectangleORpolygon.size());


#pragma omp parallel for
    for (int i = 0; i < cloud_return.points.size(); i++)
    {
        pcl::PointXYZI pt;
        pt.x = cloud_return.points[i].x, pt.y = cloud_return.points[i].y, pt.z = cloud_return.points[i].z;
        Eigen::Vector2f window_cord;
        window_cord = renderWidget_->camera->convert_3dTo2d(Eigen::Vector3f(pt.x, pt.y, pt.z));
        //camera1.cvtWindowCoordinates(pt, window_cord, proj * view);

        pcl::PointXYZI pt_trans;
        pt_trans.x = window_cord.x();
        pt_trans.y = window_cord.y();
        pt_trans.intensity = cloud_return.points[i].intensity;
        cloudIn_Prj->points[i] = pt_trans;
    }


    double* PloyXarr = new double[rectangleORpolygon.size()];
    double* PloyYarr = new double[rectangleORpolygon.size()];
    for (int i = 0; i < rectangleORpolygon.size(); i++)
    {
        PloyXarr[i] = rectangleORpolygon[i].x;
        PloyYarr[i] = rectangleORpolygon[i].y;
    }


    std::vector<int> checkEveryPoint;
    checkEveryPoint.resize(cloudIn_Prj->points.size());

#pragma omp parallel for
    for (int i = 0; i < cloudIn_Prj->points.size(); i++)
    {
        checkEveryPoint[i] = MyTool::inOrNot1n(rectangleORpolygon.size(), PloyXarr, PloyYarr, cloudIn_Prj->points[i].x, cloudIn_Prj->points[i].y);

    }
    //inside_points.reset(new PointCloudT);
    inside_points_id.clear();
    vector<int>().swap(inside_points_id);
    vector<int> outside_id;
    for (int i = 0; i < checkEveryPoint.size(); i++)
    {
        int ret = checkEveryPoint[i];
        if (1 == ret)
        {
            //PointT pt;
            //pt.x = cloud_return.points[i].x, pt.y = cloud_return.points[i].y, pt.z = cloud_return.points[i].z;
            //inside_points->points.push_back(pt);
            inside_points_id.emplace_back(i);
        }
        else
        {
            outside_id.emplace_back(i);
        }

    }
    pcl::copyPointCloud(cloud_return, inside_points_id, outCloud);
    restPointCloud_Intensity.clear();

    pcl::copyPointCloud(cloud_return, outside_id, restPointCloud_Intensity);
}

inline void clearFolder1(const QString& folderPath) {
    QDir folderDir(folderPath);
    QStringList fileList = folderDir.entryList(QDir::Files);
    foreach(const QString & fileName, fileList) {
        folderDir.remove(fileName);
    }
}

void trainStation_::setupShow_dig(int add_label_index)
{
    MyCloudPtr mycloud_ = std::make_shared<MyCloud>();
    mycloud_ = mycloud_vec[add_label_index];
    mycloud_->offset = this->mycloud.offset;
    mycloud_->toPointCloudGL();
    Eigen::Vector3d normal, nor_cen;

    //初始化子窗口
    if (1)
    {
        if (showCross_key != nullptr)
            delete showCross_key;
        normal[0] = double(sectionNormal[add_label_index][0]);
        normal[1] = double(sectionNormal[add_label_index][1]);
        normal[2] = double(sectionNormal[add_label_index][2]);

        nor_cen[0] = double(sectionNormal_[add_label_index][0]);
        nor_cen[1] = double(sectionNormal_[add_label_index][1]);
        nor_cen[2] = double(sectionNormal_[add_label_index][2]);

        showCross_key = new train_keyPoint_Edit(label_vec_sec[add_label_index], mycloud_, 
            add_label_index,step, normal, nor_cen, stakeID_distance_section[add_label_index], this);
        subRenderWidget_ = new RenderWidget(showCross_key);
        showCross_key->setContentTitle("截面点云");
        showCross_key->sectionNormal = sectionNormal[add_label_index];
        showCross_key->show();//这里显示编辑特征点的窗口
    }
    showCross_key->setContentWidget(subRenderWidget_);

    showCross_key->hide();
    showCross_key->show();



    if (dialog != nullptr && dialog->hasImg)
    {
        connect(dialog, &show_img::img_pick, showCross_key, &train_keyPoint_Edit::doAdd_label_from_Img);
        float x1, y1, x2, y2;
        double k = normal[0] / normal[1] * (-1);
        float x, y;
        if (stakeID.size() == 0)
        {
            double left = ui->sectionLong->text().toDouble();
            double right = ui->sectionLong_2->text().toDouble();

            x = left * cos(atan(k));
            y = right * sin(atan(k));
        }
        else 
        {
            x = stakeID[add_label_index][1] * cos(atan(k));
            y = stakeID[add_label_index][2] * sin(atan(k));
        }


        x1 = nor_cen[0] - x + mycloud.offset.x();
        y1 = nor_cen[1] - y + mycloud.offset.y();
        x2 = nor_cen[0] + x + mycloud.offset.x();
        y2 = nor_cen[1] + y + mycloud.offset.y();
        std::cout << "X = " << x << "  Y =" << y << std::endl;

        dialog->drawLineBetweenPoints(x1, y1, x2, y2);
    }

    connect(showCross_key, &train_keyPoint_Edit::complete_Edit, this, &trainStation_::complete_Edit);
    connect(showCross_key, &train_keyPoint_Edit::mobe_Rect, this, &trainStation_::update_Rect);


}

void trainStation_::complete_Edit(std::vector<label_points> label_edit, int index)
{
    //更新label_vec_sec、key_pt_vec、featrue_points
    key_pt_vec.clear();
    label_vec_sec[index] = label_edit;
    feature_Points.clear();
    label_vec.clear();
    sectionKeyCloud_vec.clear();

    for (int i = 0; i < label_vec_sec.size(); i++)
    {
        vector<key_point> key;
        pcl::PointCloud<pcl::PointXYZ> cloud;
        for (int j = 0; j < label_vec_sec[i].size(); j++)
        {
            pcl::PointXYZ pt;
            pt.x = label_vec_sec[i][j].point_3D.x();
            pt.y = label_vec_sec[i][j].point_3D.y();
            pt.z = label_vec_sec[i][j].point_3D.z();
            feature_Points.push_back(pt);
            cloud.push_back(pt);
            label_vec.push_back(label_vec_sec[i][j]);
            key_point pc;
            pc.pt = pt;
            key.push_back(pc);
        }
        key_pt_vec.push_back(key);
        sectionKeyCloud_vec.push_back(cloud);
    }
    QColor color_ = Qt::blue;
    Eigen::Vector4i singleColor(color_.red(), color_.green(), color_.blue(), 255);
    mycloud_vec[add_label_index]->setSingleColor(singleColor);
    mycloud_vec[add_label_index]->setAttributeMode(RENDER_COLOR_MODE::COLOR_FROM_SINGLE);
    connect(renderWidget_->toolCamera.get(), &ToolCamera::posChanged, this, &trainStation_::update_label_pos, Qt::UniqueConnection);


    QString desktop_path = QStandardPaths::writableLocation(QStandardPaths::DesktopLocation);//获取桌面路径
    QString folderPath0 = desktop_path + QDir::separator() + "SectionResults_Files" +
        QDir::separator() + "SectionsProject_File_RealTime" + QDir::separator() + "sectionKeyPts_Files";
    QDir folderDir0(folderPath0);
    if (folderDir0.exists()) {
        qDebug() << "文件夹已存在：" << folderPath0;
        /*clearFolder1(folderPath0);*/
        qDebug() << "文件夹内容已清空。";
    }
    else {
        // 创建文件夹
        if (folderDir0.mkpath(folderPath0)) {
            qDebug() << "文件夹创建成功：" << folderPath0;
        }
        else {
            qWarning() << "无法创建文件夹：" << folderPath0;
        }
    }

    /*for (int i = 0; i < mycloud_vec.size(); i++)
    {*/
    QString excel_path_0 = folderPath0 + "/" + QString::number(index + 1) + ".txt";//设置文件路径、名、格式
    char* ch;
    QByteArray ba = excel_path_0.toLatin1();
    ch = ba.data();
    if (std::remove(ch) != 0) { // 尝试删除文件
        cout << "Failed to delete file." << endl;
    }
    else {
        cout << "File deleted successfully." << endl;
    }
    ofstream out_section0;
    out_section0.open(excel_path_0.toStdString());
    int keyNum = label_vec_sec[index].size();
    for (int j = 0; j < keyNum; j++)
    {
        out_section0
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << label_vec_sec[index][j].point_3D[0] + mycloud.offset.x()
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << label_vec_sec[index][j].point_3D[1] + mycloud.offset.y()
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << label_vec_sec[index][j].point_3D[2] + mycloud.offset.z()
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << label_vec_sec[index][j].pos[0]
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << label_vec_sec[index][j].pos[1]
            << setw(20) << setiosflags(ios::fixed) << setprecision(0) << label_vec_sec[index][j].label_index
            << setw(20) << label_vec_sec[index][j].label_text.toStdString()
            << endl;
    }
    out_section0.close();
    /*}*/

    sort_by_distance();

    QString folderPath = desktop_path + QDir::separator() + "SectionResults_Files" + QDir::separator() + "SectionResults_File_RealTime";
    QDir folderDir(folderPath);
    if (folderDir.exists()) {
        qDebug() << "文件夹已存在：" << folderPath;
        clearFolder1(folderPath);
        qDebug() << "文件夹内容已清空。";
    }
    else {
        // 创建文件夹
        if (folderDir.mkpath(folderPath)) {
            qDebug() << "文件夹创建成功：" << folderPath;
        }
        else {
            qWarning() << "无法创建文件夹：" << folderPath;
        }
    }

    QString excel_path_2 = folderPath + "/sections_1.txt";//设置文件路径、名、格式
    ofstream out_section;
    out_section.open(excel_path_2.toStdString());
    for (int i = 0; i < label_vec_sec.size(); i++)
    {
        for (int j = 0; j < label_vec_sec[i].size(); j++)
        {
            out_section << "K" << setiosflags(ios::fixed) << setprecision(0) << stakeID_distance_section[i][0] << "+" << setiosflags(ios::fixed) << setprecision(2) << stakeID_distance_section[i][1]
                << setw(20) << setiosflags(ios::fixed) << setprecision(3) << label_vec_sec[i][j].pos[1] << setw(20) << setiosflags(ios::fixed) << setprecision(3) << label_vec_sec[i][j].point_3D[2] << setw(20) << label_vec_sec[i][j].label_text.toStdString() << endl;
        }
    }
    out_section.close();

    QString excel_path_3 = folderPath + "/sections_2.txt";//设置文件路径、名、格式
    ofstream out_section3;
    out_section3.open(excel_path_3.toStdString());
    for (int i = 0; i < label_vec_sec.size(); i++)
    {
        int flag_mid = 0;
        for (int j = 0; j < label_vec_sec[i].size(); j++)
        {
            if (abs(label_vec_sec[i][j].pos[1] - 0) < 0.000001)
            {
                flag_mid = j;
                break;
            }
        }

        out_section3 << int(stakeID_distance_section[i][0] * 1000 + stakeID_distance_section[i][1]) << " " << setiosflags(ios::fixed) << setprecision(3) << label_vec_sec[i][flag_mid].point_3D[2] << endl;
        for (int j = flag_mid - 1; j > 0; j--)
        {
            out_section3 << setiosflags(ios::fixed) << setprecision(1) << label_vec_sec[i][j].pos[1] << " " << setiosflags(ios::fixed) << setprecision(3) << label_vec_sec[i][j].point_3D[2] - label_vec_sec[i][flag_mid].point_3D[2]
                << " " << label_vec_sec[i][j].label_text.toStdString() << " ";
        }
        out_section3 << endl;
        for (int j = flag_mid + 1; j < label_vec_sec[i].size(); j++)
        {
            out_section3 << setiosflags(ios::fixed) << setprecision(1) << label_vec_sec[i][j].pos[1] << " " << setiosflags(ios::fixed) << setprecision(3) << label_vec_sec[i][j].point_3D[2] - label_vec_sec[i][flag_mid].point_3D[2]
                << " " << label_vec_sec[i][j].label_text.toStdString() << " ";
        }
        out_section3 << endl;
        out_section3 << endl;
    }
    out_section3.close();
}

void trainStation_::update_Rect(pcl::PointXYZ p)
{
    if (dialog != nullptr && dialog->hasImg)
    {
        dialog->drawEmptyRectAt(p.x, p.y, 50, 50);
    }
}

void trainStation_::addLabel()
{
	Nsigma = (ui->lineEdit->text()).toFloat();
	curvature_threshold = (ui->lineEdit_2->text()).toFloat(); 
	if (ui->comboBox_3->count() == 0)
		return;

    key_pt_vec.resize(mycloud_section.size());
    sectionKeyCloud_vec.resize(mycloud_section.size());
#pragma omp parallel for
    for (int i = 0; i < mycloud_section.size(); i++)
    {
        Eigen::Vector3f normal, nor_cen;
		
        vector<key_point> key_pt;
        pcl::PointCloud<pcl::PointXYZ> keyCloud;

        normal[0] = float(sectionNormal[i][0]);
        normal[1] = float(sectionNormal[i][1]);
        normal[2] = float(sectionNormal[i][2]);

        nor_cen[0] = float(sectionNormal_[i][0]);
        nor_cen[1] = float(sectionNormal_[i][1]);
        nor_cen[2] = float(sectionNormal_[i][2]);
        
        getKeyPointsFromProfile(*mycloud_section[i], nor_cen, normal, key_pt, keyCloud);

        key_pt_vec[i]=key_pt;
        sectionKeyCloud_vec[i]=keyCloud;

		pcl::PointCloud<pcl::PointXYZ>  trans_cloud;
		double k = -1 * (normal[0] / normal[1]);
		double b = nor_cen[1] - k * nor_cen[0];
		double k1 = -1 / k;

		for (int j = 0; j < mycloud_section[i]->size(); j++)
		{
			pcl::PointXYZ pt = mycloud_section[i]->points[j];
			double b1 = pt.y - k1 * pt.x;
			float x = (b1 - b) / (k - k1);
			float y = k1 * x + b1;
			pt.x = x; pt.y = y;
			trans_cloud.push_back(pt);
		}
		pcl::copyPointCloud(trans_cloud, *mycloud_vec[i]->cloud);
    }

    for (int i = 0; i < mycloud_section.size(); i++)
    {
        Eigen::Vector3f normal, nor_cen;
        std::vector<label_points> label_vec_v;
        nor_cen[0] = float(sectionNormal_[i][0]);
        nor_cen[1] = float(sectionNormal_[i][1]);
        nor_cen[2] = float(sectionNormal_[i][2]);

        double k = sectionNormal[i][1] / (sectionNormal[i][0] + 0.0000000000000001);
        double b = nor_cen[1] - k * nor_cen[0];


        for (int j = 0; j < sectionKeyCloud_vec[i].size(); j++)
        {
            pcl::PointXYZ pt;
            //pcl::PointCloud<pcl::PointXYZ> ptc;
            pt = sectionKeyCloud_vec[i][j];
            Eigen::Vector2f pos_;
            if ((sectionNormal_left[i][0]*(pt.x- nor_cen[0])+ sectionNormal_left[i][1]*(pt.y - nor_cen[1]))>0)
                pos_[1] = -sqrt((pt.x - nor_cen.x()) * (pt.x - nor_cen.x()) + (pt.y - nor_cen.y()) * (pt.y - nor_cen.y()));
            else
                pos_[1] = sqrt((pt.x - nor_cen.x()) * (pt.x - nor_cen.x()) + (pt.y - nor_cen.y()) * (pt.y - nor_cen.y()));
            pos_[0] = i;

            label_points temp_label;
            temp_label.point_3D.x() = pt.x;
            temp_label.point_3D.y() = pt.y;
            temp_label.point_3D.z() = pt.z;
            temp_label.pos = pos_;

            Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(temp_label.point_3D);

            temp_label.label_index = label_vec.size();

            QLabel* label = new QLabel(this->renderWidget_);

            label->setAttribute(Qt::WA_TranslucentBackground, true);
            temp_label.label_text = "特征点";
            label->setText(temp_label.label_text);
            label->move(label_Pos.x(), label_Pos.y());
            label->setGeometry(label_Pos.x(), label_Pos.y(),150,20);
            QFont font("Arial", 10);
            label->setFont(font);

            temp_label.label = label;
            label_vec.push_back(temp_label);
            label_vec_v.push_back(temp_label);

            feature_Points.push_back(pt);


        }
        if (trainCenterPt.size() > 0)
        {
            label_points temp_label;

            temp_label.point_3D.x() = trainCenterPt[section_Index[i]][0].x() - mycloud.offset.x();
            temp_label.point_3D.y() = trainCenterPt[section_Index[i]][0].y() - mycloud.offset.y();
            temp_label.point_3D.z() = trainCenterPt[section_Index[i]][0].z() - mycloud.offset.z();

            pcl::PointXYZ pt;
            pt.x = temp_label.point_3D.x();
            pt.y = temp_label.point_3D.y();
            pt.z = temp_label.point_3D.z();

            Eigen::Vector2f pos_;
            pos_[1] = -sqrt((pt.x - nor_cen.x()) * (pt.x - nor_cen.x()) + (pt.y - nor_cen.y()) * (pt.y - nor_cen.y()));
            pos_[0] = i;
            temp_label.pos = pos_;

            Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(temp_label.point_3D);

            temp_label.label_index = label_vec.size();
            QLabel* label = new QLabel(this->renderWidget_);

            label->setAttribute(Qt::WA_TranslucentBackground, true);
            temp_label.label_text = "左轨";
            label->setText(temp_label.label_text);
            label->move(label_Pos.x(), label_Pos.y());
            label->setGeometry(label_Pos.x(), label_Pos.y(), 150, 20);
            QFont font("Arial", 14);
            font.setBold(true);
            label->setStyleSheet("color:rgb(246,203,144)}");
            label->setFont(font);
            temp_label.label = label;
            label_vec.push_back(temp_label);
            label_vec_v.push_back(temp_label);

            key_point kp;
            kp.Name = "左轨"; kp.pt = pt;
            key_pt_vec[i].push_back(kp);
            sectionKeyCloud_vec[i].push_back(pt);
        }

        {
            label_points temp_label;
            temp_label.point_3D.x() = nor_cen[0];
            temp_label.point_3D.y() = nor_cen[1];
            temp_label.point_3D.z() = nor_cen[2];
            pcl::PointXYZ pt;
            pt.x = temp_label.point_3D.x();
            pt.y = temp_label.point_3D.y();
            pt.z = temp_label.point_3D.z();
            if (pt.z == 0)
            {
                pt.z = temp_label.point_3D.z() = mycloud_section[i]->points[1].z;
            }
            Eigen::Vector2f pos_;
            pos_[1] = 0;
            pos_[0] = i;
            temp_label.pos = pos_;
            Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(temp_label.point_3D);

            temp_label.label_index = label_vec.size();
            QLabel* label = new QLabel(this->renderWidget_);

            label->setAttribute(Qt::WA_TranslucentBackground, true);
            temp_label.label_text = "中桩";
            label->setText(temp_label.label_text);
            label->move(label_Pos.x(), label_Pos.y());
            label->setGeometry(label_Pos.x(), label_Pos.y(), 150, 20);

            QFont font("Arial", 14);
            font.setBold(true);
            label->setStyleSheet("color:rgb(246,203,144)}");
            label->setFont(font);

            temp_label.label = label;
            label_vec.push_back(temp_label);
            label_vec_v.push_back(temp_label);

            key_point kp;
            kp.Name = "中桩"; kp.pt = pt;
            key_pt_vec[i].push_back(kp);
            sectionKeyCloud_vec[i].push_back(pt);
        }
        if (trainCenterPt.size() > 0)
        {
            label_points temp_label;
            temp_label.point_3D.x() = trainCenterPt[section_Index[i]][1].x() - mycloud.offset.x();
            temp_label.point_3D.y() = trainCenterPt[section_Index[i]][1].y() - mycloud.offset.y();
            temp_label.point_3D.z() = trainCenterPt[section_Index[i]][1].z() - mycloud.offset.z();
            pcl::PointXYZ pt;
            pt.x = temp_label.point_3D.x();
            pt.y = temp_label.point_3D.y();
            pt.z = temp_label.point_3D.z();
            Eigen::Vector2f pos_;
            pos_[1] = sqrt((pt.x - nor_cen.x()) * (pt.x - nor_cen.x()) + (pt.y - nor_cen.y()) * (pt.y - nor_cen.y()));
            pos_[0] = i;
            temp_label.pos = pos_;

            Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(temp_label.point_3D);

            temp_label.label_index = label_vec.size();
            QLabel* label = new QLabel(this->renderWidget_);

            label->setAttribute(Qt::WA_TranslucentBackground, true);
            temp_label.label_text = "右轨";
            label->setText(temp_label.label_text);
            label->move(label_Pos.x(), label_Pos.y());
            label->setGeometry(label_Pos.x(), label_Pos.y(), 150, 20);
            QFont font("Arial", 14);
            font.setBold(true);
            label->setStyleSheet("color:rgb(246,203,144)}");
            label->setFont(font);
            temp_label.label = label;
            label_vec.push_back(temp_label);
            label_vec_v.push_back(temp_label);

            key_point kp;
            kp.Name = "右轨"; kp.pt = pt;
            key_pt_vec[i].push_back(kp);
            sectionKeyCloud_vec[i].push_back(pt);
        }

		for (int j = -3; j <= 3; j++)
		{
			label_points temp_label;
			double dis = j * 10;//偏距
			if (j == 0)
				continue;
			double k = -1 * sectionNormal[i][0] / (sectionNormal[i][1] + 0.0000000000000001);
			double apha = atan(k);


            temp_label.point_3D.x() = nor_cen[0] + dis * (-sectionNormal[i][1] / sqrt(sectionNormal[i][0] * sectionNormal[i][0] + sectionNormal[i][1] * sectionNormal[i][1]));
            temp_label.point_3D.y() = nor_cen[1] + dis * (sectionNormal[i][0] / sqrt(sectionNormal[i][0] * sectionNormal[i][0] + sectionNormal[i][1] * sectionNormal[i][1]));
			temp_label.point_3D.z() = nor_cen[2];
			
			pcl::PointXYZ pt;
			pt.x = temp_label.point_3D.x();
			pt.y = temp_label.point_3D.y();
			pt.z = temp_label.point_3D.z();
			if (pt.z == 0)
			{
				pt.z = temp_label.point_3D.z() = mycloud_section[i]->points[1].z;
			}
			Eigen::Vector2f pos_;
			pos_[1] = j * 10;
			pos_[0] = i;
			temp_label.pos = pos_;

			Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(temp_label.point_3D);

			temp_label.label_index = label_vec.size();
			QLabel* label = new QLabel(this->renderWidget_);

			label->setAttribute(Qt::WA_TranslucentBackground, true);
			temp_label.label_text = QString::number(dis);
			label->setText(temp_label.label_text);
			label->move(label_Pos.x(), label_Pos.y());
			label->setGeometry(label_Pos.x(), label_Pos.y(), 150, 20);
			QFont font("Arial", 14);
			font.setBold(true);
			label->setStyleSheet("color:rgb(246,203,144)}");
			label->setFont(font);
			temp_label.label = label;
			label_vec.push_back(temp_label);
			label_vec_v.push_back(temp_label);

			key_point kp;
			kp.Name = MyTool::fromQString(temp_label.label_text); kp.pt = pt;
			key_pt_vec[i].push_back(kp);
			sectionKeyCloud_vec[i].push_back(pt);
		}

        label_vec_sec.push_back(label_vec_v);
    }
}

void trainStation_::showLabel()
{
    emit checkEdit_Property();


    if (input_Section->points.size() < 1)
    {
        QMessageBox::information(this, tr("Error"), tr("no points are selected."));
        return;
    }
    QString name = key_Points_name.right(19);
    if (name.right(9) != "keyPoints")
    {
        QMessageBox::information(this, tr("Error"), tr("Please check a keyPoints'cloud"));
        return;
    }
    for (int i = 0; i < label_vec.size(); i++)
    {
        label_vec[i].label->hide();
    }

    QString ID ;
    if (name.at(0) != "_")
        ID = name.left(2);
    else
        ID = name.at(1);
    int index = ID.toInt() - 1;

    renderWidget_->camera->setView_n(FRONT_VIEW, sectionNormal[index]);

    for (int i = 0; i < label_vec_sec[index].size(); i++)
    {
        if (label_vec_sec[index][i].label->isVisible())
            label_vec_sec[index][i].label->hide();
        else
        {
            //label_vec_sec[index].clear
            label_vec_sec[index][i].label->show();
            Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(label_vec_sec[index][i].point_3D);
            label_vec_sec[index][i].label->move(label_Pos.x(), label_Pos.y());

        }
    }
}

void trainStation_::begin_add()
{
    this->disconnect(renderWidget_->toolPick.get(), 0, 0, 0);
    renderWidget_->toolManager->changeTool(PickPointTool);
    viewerEvent_callback = connect(renderWidget_->toolPick.get(), &ToolPick::pickPointCallback, this, &trainStation_::doAdd_label, Qt::UniqueConnection);
   
}

void trainStation_::doAdd_label(Eigen::Vector3f& worldPoint)
{
    if (add_label_index < 1)
        return;
    pcl::PointXYZ using_point;
    using_point.x = worldPoint[0];
    using_point.y = worldPoint[1];
    using_point.z = worldPoint[2];

    std::vector<float> l;//储存选的点到每一个截面点云的最小距离

    for (int i = 0; i < kdtree_vec.size(); i++)
    {
        std::vector<int> ptIdxByKNN(1);      //存储查询点近邻索引
        std::vector<float> ptKNN(1); 		//存储近邻点对应距离平方
        int n = kdtree_vec[i].nearestKSearch(using_point, 1, ptIdxByKNN, ptKNN);
        l.push_back(ptKNN[0]);
    }

    auto min = min_element(l.begin(), l.end());
    int indexOfMax = std::distance(l.begin(), min);
    QColor color_ = Qt::red;
    add_label_index = indexOfMax;
    Eigen::Vector4i singleColor(color_.red(), color_.green(), color_.blue(), 255);
    mycloud_vec[add_label_index]->setSingleColor(singleColor);
    mycloud_vec[add_label_index]->setAttributeMode(RENDER_COLOR_MODE::COLOR_FROM_SINGLE);

    setupShow_dig(add_label_index);
}

void trainStation_::add_label(QString qs, pcl::PointXYZ pt, Eigen::Vector2f pos_)
{
    label_points temp_label;
    temp_label.point_3D.x() = pt.x;
    temp_label.point_3D.y() = pt.y;
    temp_label.point_3D.z() = pt.z;
    temp_label.pos = pos_;

    Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(temp_label.point_3D);
    temp_label.label_index = label_vec.size();
    QLabel* label = new QLabel(this->renderWidget_);
    label->setAttribute(Qt::WA_TranslucentBackground, true);
    temp_label.label_text = qs;
    temp_label.label->setStyleSheet("color:rgb(246,203,144)}");
    label->setText(temp_label.label_text);
    label->setGeometry(label_Pos.x(), label_Pos.y(), 150, 20);
    QFont font("Arial", 14);
    label->setFont(font);
    label->show();
    temp_label.label = label;

    label_vec.push_back(temp_label);

    feature_Points.push_back(pt);
    label_vec_sec[add_label_index].push_back(label_vec[label_vec.size() - 1]);
}

void trainStation_::beginEdit()
{
    emit checkEdit_Property();

    if (input_Section->points.size() < 1)
    {
        QMessageBox::information(this, tr("Error"), tr("no points are selected."));
        return;
    }
    QString name = key_Points_name.right(11);
    //renderWidget_->getProgressiveRenderMap().at(key_Points_name)->set
    if (name.right(7) != "section")
    {
        QMessageBox::information(this, tr("Error"), tr("Please check a section'cloud"));
        return;
    }
    QString ID;
    if (name.at(0) != "_"&& name.at(1) != "_")
        ID = name.left(3);
    if (name.at(0) != "_" && name.at(1) == "_")
        ID = name.at(2);
    if (name.at(0) == "_" && name.at(1) != "_")
    {
        QString name_= name.right(10);
        ID = name_.left(2);
    }

    add_label_index = ID.toInt() - 1;
    std::cout << "add_label_index:" << add_label_index << endl;
    type = mycloud_vec[add_label_index]->getAttributeMode();

    QColor color_ = Qt::red;
    Eigen::Vector4i singleColor(color_.red(), color_.green(), color_.blue(), 255);
    mycloud_vec[add_label_index]->setSingleColor(singleColor);
    mycloud_vec[add_label_index]->setAttributeMode(RENDER_COLOR_MODE::COLOR_FROM_SINGLE);
    
    //if (this->dialog != nullptr && this->dialog->hasImg)
    //{
    //    //this->dialog->movePixelToCenter(sectionNormal_[add_label_index][0], sectionNormal_[add_label_index][1]);
    //}

    setupShow_dig(add_label_index);
}


void trainStation_::doEdit(Eigen::Vector3f& worldPoint)
{

    pcl::PointXYZ using_point;
    using_point.x = worldPoint[0];
    using_point.y = worldPoint[1];
    using_point.z = worldPoint[2];

    pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    std::vector<int> ptIdxByKNN(1);      //存储查询点近邻索引
    std::vector<float> ptKNN(1); 		//存储近邻点对应距离平方
    pcl::copyPointCloud(feature_Points, *cloud);
    kdtree.setInputCloud(cloud);        //设置搜索空间

    int n = kdtree.nearestKSearch(using_point, 1, ptIdxByKNN, ptKNN);
    
}

void trainStation_::update_label_pos()
{
    for (int i = 0; i < label_vec_1.size(); i++)
    {
        Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(label_vec_1[i].point_3D);
        label_vec_1[i].label->move(label_Pos.x(), label_Pos.y());
    } 
}

inline double setprecision_(double a)
{
    a = floor(a * 10000.000f + 0.5) / 10000.000f;
    return a;
}

void trainStation_::save_Property_label()
{
    sectionFileNum++;
    if (label_vec_sec.size() < 1)
        return;

    sort_by_distance();

    QString desktop_path = QStandardPaths::writableLocation(QStandardPaths::DesktopLocation);//获取桌面路径
    QString folderPath = desktop_path + QDir::separator() + "SectionResults_Files";
    QString folderPath2;

    QDir folderDir(folderPath);
    if (folderDir.exists()) {
        qDebug() << "文件夹已存在：" << folderPath;
        // 清空文件夹内容
        QDate date = QDate::currentDate();
        QTime time = QTime::currentTime();
        QString da = date.toString("yyyy-MM-dd");
        QString ti = time.toString("hh-mm-ss");
        folderPath2 = folderPath + QDir::separator() + "SectionResults_File_" + da + "_" + ti;
        QDir folderDir2(folderPath2);
        folderDir2.mkpath(folderPath2);
       /* clearFolder1(folderPath);*/
        qDebug() << "文件夹内容已清空。";
    }
    else {
        // 创建文件夹
        if (folderDir.mkpath(folderPath)) {
            QDate date = QDate::currentDate();
            QTime time = QTime::currentTime();
            QString da = date.toString("yyyy-MM-dd");
            QString ti = time.toString("hh-mm-ss");
            folderPath2 = folderPath + QDir::separator() + "SectionResults_File_" + da + "_" + ti;
            QDir folderDir2(folderPath2);
            folderDir2.mkpath(folderPath2);
            qDebug() << "文件夹创建成功：" << folderPath;
        }
        else {
            qWarning() << "无法创建文件夹：" << folderPath;
        }
    }

    QString excel_path_2 = folderPath2 + "/sections_1.txt";//设置文件路径、名、格式
    ofstream out_section;
    out_section.open(excel_path_2.toStdString());
    for (int i = 0; i < label_vec_sec.size(); i++)
    {
        for (int j = 0; j < label_vec_sec[i].size(); j++)
        {
            out_section << "K" << setiosflags(ios::fixed) << setprecision(0) << stakeID_distance_section[i][0] <<"+"<< setiosflags(ios::fixed) << setprecision(2) << stakeID_distance_section[i][1]
                << setw(20) << setiosflags(ios::fixed) << setprecision(3) << label_vec_sec[i][j].pos[1] << setw(20) << setiosflags(ios::fixed) << setprecision(3) << label_vec_sec[i][j].point_3D[2] << setw(20) << label_vec_sec[i][j].label_text.toStdString() << endl;
        }
    }
    out_section.close();

    QString excel_path_3 = folderPath2 + "/sections_2.txt";//设置文件路径、名、格式
    ofstream out_section3;
    out_section3.open(excel_path_3.toStdString());
    for (int i = 0; i < label_vec_sec.size(); i++)
    {
        int flag_mid = 0;
        for (int j = 0; j < label_vec_sec[i].size(); j++)
        {
            if (abs(label_vec_sec[i][j].pos[1]-0)<0.000001)
            {
                flag_mid = j;
                break;
            }
        }

        out_section3 << int(stakeID_distance_section[i][0] * 1000 + stakeID_distance_section[i][1]) << " " << setiosflags(ios::fixed) << setprecision(3) << label_vec_sec[i][flag_mid].point_3D[2] << endl;
        for (int j = flag_mid - 1; j > 0; j--)
        {
            out_section3 << setiosflags(ios::fixed)<< setprecision(1) << label_vec_sec[i][j].pos[1] << " " << setiosflags(ios::fixed) << setprecision(3) << label_vec_sec[i][j].point_3D[2] - label_vec_sec[i][flag_mid].point_3D[2]
                << " " << label_vec_sec[i][j].label_text.toStdString() << " ";
        }
        out_section3 <<endl;
        for (int j = flag_mid + 1; j < label_vec_sec[i].size(); j++)
        {
            out_section3 << setiosflags(ios::fixed) << setprecision(1) << label_vec_sec[i][j].pos[1] << " " << setiosflags(ios::fixed) << setprecision(3) << label_vec_sec[i][j].point_3D[2] - label_vec_sec[i][flag_mid].point_3D[2]
                << " " << label_vec_sec[i][j].label_text.toStdString() << " ";
        }
        out_section3 << endl;
        out_section3<< endl;
    }
    out_section3.close();

    QMessageBox::information(NULL, "", "路基横断面特征点已保存");



    //if (!excel_path_1.isEmpty()) {
    //    QAxObject* excel = new QAxObject(this);
    //    excel->setControl("Excel.Application");//连接Excel控件
    //    excel->dynamicCall("SetVisible (bool Visible)", "false");//不显示窗体
    //    excel->setProperty("DisplayAlerts", true);//不显示任何警告信息。如果为true那么在关闭是会出现类似“文件已修改，是否保存”的提示
    //
    //    QAxObject* workbooks = excel->querySubObject("WorkBooks");//获取工作簿集合
    //    workbooks->dynamicCall("Add");//新建一个工作簿
    //    QAxObject* workbook = excel->querySubObject("ActiveWorkBook");//获取当前工作簿
    //    QAxObject* worksheets = workbook->querySubObject("Sheets");//获取工作表集合
    //    QAxObject* worksheet = worksheets->querySubObject("Item(int)", 1);//获取工作表集合的工作表1，即sheet1
    //    QAxObject* range;
    //    QAxObject* cellA, * cellB, * cellC, * cellD;
    //
    //    //设置标题
    //    int cellrow = 1;
    //    QString A = "A" + QString::number(cellrow);//设置要操作的单元格，如A1
    //    QString B = "B" + QString::number(cellrow);
    //    QString C = "C" + QString::number(cellrow);
    //    QString D = "D" + QString::number(cellrow);
    //    /* QString E = "E" + QString::number(cellrow);*/
    //
    //    cellA = worksheet->querySubObject("Range(QVariant, QVariant)", A);//获取单元格
    //    cellB = worksheet->querySubObject("Range(QVariant, QVariant)", B);
    //    cellC = worksheet->querySubObject("Range(QVariant, QVariant)", C);
    //    cellD = worksheet->querySubObject("Range(QVariant, QVariant)", D);
    //    /* cellE = worksheet->querySubObject("Range(QVariant, QVariant)", E);*/
    //    cellA->dynamicCall("SetValue(const QVariant&)", QVariant("中桩"));//设置单元格的值
    //    range = worksheet->querySubObject("Range(const QString&)", A); //设置A单元格元素居中显示
    //    range->setProperty("HorizontalAlignment", -4108);//xlCenter
    //    range->setProperty("VerticalAlignment", -4108);//xlCenter
    //    cellB->dynamicCall("SetValue(const QVariant&)", QVariant("偏距"));
    //    range = worksheet->querySubObject("Range(const QString&)", B); //设置A单元格元素居中显示
    //    range->setProperty("HorizontalAlignment", -4108);//xlCenter
    //    range->setProperty("VerticalAlignment", -4108);//xlCenter
    //    cellC->dynamicCall("SetValue(const QVariant&)", QVariant("高程"));
    //    range = worksheet->querySubObject("Range(const QString&)", C); //设置A单元格元素居中显示
    //    range->setProperty("HorizontalAlignment", -4108);//xlCenter
    //    range->setProperty("VerticalAlignment", -4108);//xlCenter
    //    cellD->dynamicCall("SetValue(const QVariant&)", QVariant("说明"));
    //    range = worksheet->querySubObject("Range(const QString&)", D); //设置A单元格元素居中显示
    //    range->setProperty("HorizontalAlignment", -4108);//xlCenter
    //    range->setProperty("VerticalAlignment", -4108);//xlCenter
    //   /* cellE->dynamicCall("SetValue(const QVariant&)", QVariant("KW地址"));*/
    //    int num = 0;
    //    for (int i = 0; i < label_vec_sec.size(); i++)
    //    {
    //        for (int j = 0; j < label_vec_sec[i].size(); j++)
    //        {
    //            QString A = "A" + QString::number(num + 2);//设置要操作的单元格，如A1
    //            QString B = "B" + QString::number(num + 2);
    //            QString C = "C" + QString::number(num + 2);
    //            QString D = "D" + QString::number(num + 2);
    //            /*QString E = "E" + QString::number(i + 3);*/
    //            cellA = worksheet->querySubObject("Range(QVariant, QVariant)", A);//获取单元格
    //            cellB = worksheet->querySubObject("Range(QVariant, QVariant)", B);
    //            cellC = worksheet->querySubObject("Range(QVariant, QVariant)", C);
    //            cellD = worksheet->querySubObject("Range(QVariant, QVariant)", D);
    //            /*  cellE = worksheet->querySubObject("Range(QVariant, QVariant)", E);*/
    //
    //            cellA->dynamicCall("SetValue(const QVariant&)", QVariant("K" + QString::number(stakeID_distance_section[i][0]) + "+" + QString::number(setprecision_(stakeID_distance_section[i][1]))));//设置单元格的值
    //            range = worksheet->querySubObject("Range(const QString&)", A); //设置A单元格元素居中显示
    //            range->setProperty("HorizontalAlignment", -4108);//xlCenter
    //            range->setProperty("VerticalAlignment", -4108);//xlCenter
    //
    //            cellB->dynamicCall("SetValue(const QVariant&)", QVariant(label_vec_sec[i][j].pos[1]));
    //            range = worksheet->querySubObject("Range(const QString&)", B); //设置B单元格元素居中显示
    //            range->setProperty("HorizontalAlignment", -4108);//xlCenter
    //            range->setProperty("VerticalAlignment", -4108);//xlCenter
    //
    //            cellC->dynamicCall("SetValue(const QVariant&)", QVariant(label_vec_sec[i][j].point_3D[2]));
    //            range = worksheet->querySubObject("Range(const QString&)", C); //设置C单元格元素居中显示
    //            range->setProperty("HorizontalAlignment", -4108);//xlCenter
    //            range->setProperty("VerticalAlignment", -4108);//xlCenter
    //
    //            cellD->dynamicCall("SetValue(const QVariant&)", QVariant(label_vec_sec[i][j].label_text));
    //            range = worksheet->querySubObject("Range(const QString&)", D); //设置D单元格元素居中显示
    //            range->setProperty("HorizontalAlignment", -4108);//xlCenter
    //            range->setProperty("VerticalAlignment", -4108);//xlCenter
    //
    //            //cellE->dynamicCall("SetValue(const QVariant&)", QVariant(4));
    //            //range = worksheet->querySubObject("Range(const QString&)", E); //设置E单元格元素居中显示
    //            //range->setProperty("HorizontalAlignment", -4108);//xlCenter
    //            //range->setProperty("VerticalAlignment", -4108);//xlCenter
    //            num++;
    //        }
    //    }
    //
    //    workbook->dynamicCall("SaveAs(const QString&)", QDir::toNativeSeparators(excel_path_1));//保存至filepath，注意一定要用QDir::toNativeSeparators将路径中的"/"转换为"\"，不然一定保存不了。
    //    workbook->dynamicCall("Close()");//关闭工作簿
    //    excel->dynamicCall("Quit()");//关闭excel
    //    delete excel;
    //    excel = NULL;
    //    QMessageBox::information(NULL, "", "路基横断面特征点已保存");
    //}
}

void trainStation_::insertLinePoints(pcl::PointCloud<pcl::PointXYZ>& cloud_, float step_k)
{
	pcl::PointXYZ pt;
	pcl::PointCloud<pcl::PointXYZ> T;
	T.points.emplace_back(cloud_.points[0]);
	pcl::PointXYZ startPt = cloud_.points[0];
	pcl::PointXYZ endPt = cloud_.points[1];
	Eigen::Vector3d normal;
	for (int i = 2; i < cloud_.size(); i++)
	{
		normal[0] = endPt.x - startPt.x;
		normal[1] = endPt.y - startPt.y;
		double dis = sqrt(normal[0] * normal[0] + normal[1] * normal[1]);
		double dis_insert = 0;
		int count = 0;
		while (1)
		{
			count++;
			pt.x = startPt.x + count * step_k * normal[0] / dis;
			pt.y = startPt.y + count * step_k * normal[1] / dis;
            dis_insert = sqrt((pt.x - startPt.x) * (pt.x - startPt.x) + (pt.y - startPt.y) * (pt.y - startPt.y));
            pt.z = startPt.z + (dis_insert / dis) * (endPt.z - startPt.z);
			if (dis_insert < dis)
				T.points.emplace_back(pt);
			else
				break;
		}
        int T_points_num = T.points.size();
		startPt = T.points[T_points_num - 1];
		endPt = cloud_.points[i];
	}

    int T_points_num = T.points.size();
	startPt = T.points[T_points_num - 1];
    int cloud_points_num = cloud_.points.size();
    endPt = cloud_.points[cloud_points_num - 1];
	normal[0] = endPt.x - startPt.x;
	normal[1] = endPt.y - startPt.y;
	double dis = sqrt(normal[0] * normal[0] + normal[1] * normal[1]);
	double dis_insert = 0;
	int count = 0;
    while (1)
    {
        count++;
        pt.x = startPt.x + count * step_k * normal[0] / dis;
        pt.y = startPt.y + count * step_k * normal[1] / dis;
        dis_insert = sqrt((pt.x - startPt.x) * (pt.x - startPt.x) + (pt.y - startPt.y) * (pt.y - startPt.y));
        pt.z = startPt.z + (dis_insert / dis) * (endPt.z - startPt.z);
        if (dis_insert < dis)
            T.points.emplace_back(pt);
        else
            break;
    }
	pcl::copyPointCloud(T, cloud_);
}

void trainStation_::generate_stakeID_2(double reference)
{
    pcl::PointCloud<PointT>::Ptr cloud_center_pt(new pcl::PointCloud<PointT>);
    cloud_center_pt->width = cloud_c.size();
    cloud_center_pt->height = 1;
    cloud_center_pt->resize(cloud_c.size());
    for (int i = 0; i < cloud_c.size(); i++)
    {
        cloud_center_pt->points[i].x = cloud_c.points[i].x ;
        cloud_center_pt->points[i].y = cloud_c.points[i].y ;
        cloud_center_pt->points[i].z = 0;
    }
    std::cout << "cloud_center_pt:" << cloud_center_pt->size() << endl;
    /**********************************设置参考点**********************************/
    int refID = 0;
    pcl::KdTreeFLANN<PointT>kdtree_reference;
    kdtree_reference.setInputCloud(cloud_center_pt);
    // 在半径r内搜索近邻
    std::vector<int> pointIdxRadiusSearch_ref;
    std::vector<float> pointRadiusSquaredDistance_ref;
    double radius_ref = 3.0;

    PointT searchPoint2;
    searchPoint2.x = referenceCenterPt[0];
    searchPoint2.y = referenceCenterPt[1];
    searchPoint2.z = 0;
    if (kdtree_reference.radiusSearch(searchPoint2, radius_ref, pointIdxRadiusSearch_ref, pointRadiusSquaredDistance_ref) > 0)
    {
        double mindis = 1000000;
        int index = 0;
        for (int j = 0; j < pointIdxRadiusSearch_ref.size(); j++)
        {
            if (pointRadiusSquaredDistance_ref[j] < mindis)
            {
                mindis = pointRadiusSquaredDistance_ref[j];
                index = j;
            }
        }
        refID = pointIdxRadiusSearch_ref[index];
    }
    /******************************************************************************/
    double dis = 0;
    Vector3d stakeIdDistance;
    int step_count = 0;
    stakeIdDistance[0] = referenceCenterID;
    stakeIdDistance[1] = centerPtStartDistance;
    stakeIdDistance[2] = 0;
    stakeID_distance_2.push_back(stakeIdDistance);
    for (int i = refID - 1; i > 0; i--)
    {
        dis += 0.01;
        double distance = reference - dis;
        stakeIdDistance[0] = int(distance) / 1000;
        stakeIdDistance[1] = fmod(distance, 1000);
        stakeIdDistance[2] = 0;

        if (abs(fmod(distance, 1000) - 1000) < 0.000001)
        {
            stakeIdDistance[0]++;
            stakeIdDistance[1] = 0;
        }
        stakeID_distance_2.push_back(stakeIdDistance);
    }
    reverse(stakeID_distance_2.begin(), stakeID_distance_2.end());
    dis = 0;
    for (int i = refID + 1; i < cloud_c.size(); i++)
    {
        dis += 0.01;
        double distance = reference + dis;
        stakeIdDistance[0] = int(distance) / 1000;
        stakeIdDistance[1] = fmod(distance, 1000);
        stakeIdDistance[2] = 0;

        if (abs(fmod(distance, 1000) - 1000) < 0.000001)
        {
            stakeIdDistance[0]++;
            stakeIdDistance[1] = 0;
        }
        stakeID_distance_2.push_back(stakeIdDistance);
    }
}

void trainStation_::generate_stakeID()
{
	pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
	cloud->points.resize(cloud_c.size());
	for (int i = 0; i < cloud_c.size(); i++)
	{
		cloud->points[i].x = cloud_c.points[i].x;
		cloud->points[i].y = cloud_c.points[i].y;
		cloud->points[i].z = cloud_c.points[i].z;
	}
	pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
	kdtree.setInputCloud(cloud);//设置搜索空间

    for (int i = 0; i <trainCenterPt.size();i++)
    {
		std::vector<int> ptIdxByKNN(1);      //存储查询点近邻索引
		std::vector<float> ptKNN(1); 		 //存储近邻点对应距离平方
		pcl::PointXYZ using_point;
		using_point.x = trainCenterPt[i][2][0];
		using_point.y = trainCenterPt[i][2][1];
		using_point.z = trainCenterPt[i][2][2];
        int n = kdtree.nearestKSearch(using_point, 1, ptIdxByKNN, ptKNN);
        Vector3d stake;
        stake[0]=stakeID_distance_2[ptIdxByKNN[0]][0];
        stake[1]=stakeID_distance_2[ptIdxByKNN[0]][1];
        stakeID_distance.push_back(stake);
        ptIdxByKNN.clear();
        ptKNN.clear();
    }

	pcl::PointCloud<pcl::PointXYZ>::Ptr left_train_pcd_(new pcl::PointCloud<pcl::PointXYZ>);
	pcl::PointCloud<pcl::PointXYZ>::Ptr right_train_pcd_(new pcl::PointCloud<pcl::PointXYZ>);
	for (int i = 0; i < trainCenterPt.size(); i++)
	{
		pcl::PointXYZ p;
		p.x = trainCenterPt[i][0][0];
		p.y = trainCenterPt[i][0][1];
		p.z = trainCenterPt[i][0][2];
		left_train_pcd_->push_back(p);
		p.x = trainCenterPt[i][1][0];
		p.y = trainCenterPt[i][1][1];
		p.z = trainCenterPt[i][1][2];
		right_train_pcd_->push_back(p);
	}
	renderWidget_->addPoints(left_train_pcd_, "left_train_points", 255, 0, 0, 10);
	renderWidget_->addPoints(right_train_pcd_, "right_train_points", 255, 0, 0, 10);
}

void trainStation_::save_trail_centerPt()//保存轨道点及轨道中心点
{
	if (trainCenterPt.size() == 0)
	{
		QMessageBox::information(NULL, "", "无轨道点！");
		return;
	}

	QString desktop_path = QStandardPaths::writableLocation(QStandardPaths::DesktopLocation);//获取桌面路径

	QDate date = QDate::currentDate();
	QTime time = QTime::currentTime();
	QString da = date.toString("yyyy-MM-dd");
	QString ti = time.toString("hh-mm-ss");

	QString folderPath = desktop_path + QDir::separator() + "TrainResults_Files" + QDir::separator() + "TrainResults_File" + da + "_" + ti;

	QDir folderDir(folderPath);
	if (folderDir.exists()) {
		qDebug() << "文件夹已存在：" << folderPath;
		// 清空文件夹内容
		clearFolder1(folderPath);
		qDebug() << "文件夹内容已清空。";
	}
	else {
		// 创建文件夹
		if (folderDir.mkpath(folderPath)) {
			qDebug() << "文件夹创建成功：" << folderPath;
		}
		else {
			qWarning() << "无法创建文件夹：" << folderPath;
		}
	}

	stakeID_distance.clear();

	bool ok;
	QString centerPtStep = QInputDialog::getText(this, tr("轨道中心点保存"), tr("请输入保存轨道中心点间隔："), QLineEdit::Normal, QString::number(5, 'f', 2), &ok);

	if (ok)
	{
		int start_flag = 0;
		for (long i = 0; i < trainCenterPt.size() - 1; i++)
		{
			if ((abs(fmod(stakeID_distance_2[i][0] * 1000 + stakeID_distance_2[i][1], centerPtStep.toDouble())) < 0.000001) || (abs(fmod(stakeID_distance_2[i][0] * 1000 + stakeID_distance_2[i][1], centerPtStep.toDouble()) - centerPtStep.toDouble()) < 0.000001))
			{
				start_flag = i;
				break;
			}
		}

		for (long i = start_flag; i < trainCenterPt.size() - 1; i++)
		{
			Vector3d dis_stake;
			if ((abs(fmod(stakeID_distance_2[i][0] * 1000 + stakeID_distance_2[i][1], centerPtStep.toDouble())) < 0.000001) || (abs(fmod(stakeID_distance_2[i][0] * 1000 + stakeID_distance_2[i][1], centerPtStep.toDouble()) - centerPtStep.toDouble()) < 0.000001))
			{
				dis_stake = stakeID_distance_2[i];
				stakeID_distance.push_back(dis_stake);
				sub_trainCenterPt.push_back(trainCenterPt[i]);
			}
		}

		QString excel_path_3 = folderPath + "/trainCenterPoints" ".txt";//设置文件路径、名、格式
		ofstream out_trainCenter3(excel_path_3.toStdString());
		for (int i = 0; i < sub_trainCenterPt.size(); i++)
		{
			out_trainCenter3 << "K" << setiosflags(ios::fixed) << setprecision(0) << stakeID_distance[i][0] << "+" << setiosflags(ios::fixed) << setprecision(2) << stakeID_distance[i][1]
				<< setw(20) << setiosflags(ios::fixed) << setprecision(4) << sub_trainCenterPt[i][0][0] + mycloud.offset.x() << setw(20) << setiosflags(ios::fixed) << setprecision(4) << sub_trainCenterPt[i][0][1] + mycloud.offset.y() << setw(20) << setiosflags(ios::fixed) << setprecision(4) << sub_trainCenterPt[i][0][2] + mycloud.offset.z()
				<< setw(20) << setiosflags(ios::fixed) << setprecision(4) << sub_trainCenterPt[i][1][0] + mycloud.offset.x() << setw(20) << setiosflags(ios::fixed) << setprecision(4) << sub_trainCenterPt[i][1][1] + mycloud.offset.y() << setw(20) << setiosflags(ios::fixed) << setprecision(4) << sub_trainCenterPt[i][1][2] + mycloud.offset.z()
				<< setw(20) << setiosflags(ios::fixed) << setprecision(4) << sub_trainCenterPt[i][2][0] + mycloud.offset.x() << setw(20) << setiosflags(ios::fixed) << setprecision(4) << sub_trainCenterPt[i][2][1] + mycloud.offset.y() << setw(20) << setiosflags(ios::fixed) << setprecision(4) << sub_trainCenterPt[i][2][2] + mycloud.offset.z()
				<< endl;
		}
		out_trainCenter3.close();

		for (int i = 0; i < centerPointChains.size(); i++)
		{
			QString excel_path_2 = folderPath + "/dis_trainCenterPoints" + QString::number(i + 1) + ".txt";//设置文件路径、名、格式
			ofstream out_trainCenter(excel_path_2.toStdString());
			double dis = 0;
			int start_flag = 0;
			for (int j = 0; j < centerPointChains[i].size() - 1; j++)
			{
				if (abs(fmod(centerPointChains[i][j].dis, centerPtStep.toDouble())) < 0.000001 || (abs(fmod(centerPointChains[i][j].dis, centerPtStep.toDouble()) - centerPtStep.toDouble()) < 0.000001))
				{
					start_flag = j;
					break;
				}
			}
			for (int j = start_flag; j < centerPointChains[i].size() - 1; j++)
			{
				if (abs(fmod(centerPointChains[i][j].dis, centerPtStep.toDouble())) < 0.000001 || (abs(fmod(centerPointChains[i][j].dis, centerPtStep.toDouble()) - centerPtStep.toDouble()) < 0.000001))
				{
					double d = 0;
					int k = 0;
					k = int(centerPointChains[i][j].dis) / 1000;
					d = fmod(centerPointChains[i][j].dis, 1000);
					if (abs(fmod(centerPointChains[i][j].dis, 1000) - 1000) < 0.000001)
					{
						k++;
						d = 0;
					}
					out_trainCenter << "K" << setiosflags(ios::fixed) << setprecision(0) << k << "+" << setiosflags(ios::fixed) << setprecision(4) << d
						<< setw(20) << setiosflags(ios::fixed) << setprecision(4) << centerPointChains[i][j].l_points[0] + mycloud.offset.x() << setw(20) << setiosflags(ios::fixed) << setprecision(4) << centerPointChains[i][j].l_points[1] + mycloud.offset.y() << setw(20) << setiosflags(ios::fixed) << setprecision(4) << centerPointChains[i][j].l_points[2] + mycloud.offset.z()
						<< setw(20) << setiosflags(ios::fixed) << setprecision(4) << centerPointChains[i][j].r_points[0] + mycloud.offset.x() << setw(20) << setiosflags(ios::fixed) << setprecision(4) << centerPointChains[i][j].r_points[1] + mycloud.offset.y() << setw(20) << setiosflags(ios::fixed) << setprecision(4) << centerPointChains[i][j].r_points[2] + mycloud.offset.z()
						<< setw(20) << setiosflags(ios::fixed) << setprecision(4) << centerPointChains[i][j].points[0] + mycloud.offset.x() << setw(20) << setiosflags(ios::fixed) << setprecision(4) << centerPointChains[i][j].points[1] + mycloud.offset.y() << setw(20) << setiosflags(ios::fixed) << setprecision(4) << centerPointChains[i][j].points[2] + mycloud.offset.z()
						<< endl;
				}
			}
			out_trainCenter.close();

			QString excel_path_2_1 = folderPath + "/trainCenterPoints_jiami" + QString::number(i + 1) + ".txt";//设置文件路径、名、格式
			ofstream out_trainCenter_1(excel_path_2_1.toStdString());

			for (int j = 0; j < centerPointChains[i].size() - 1; j++)
			{
				out_trainCenter_1 << setiosflags(ios::fixed) << setprecision(4) << centerPointChains[i][j].dis << setw(20) << setiosflags(ios::fixed) << setprecision(4) << centerPointChains[i][j].l_points[0] + mycloud.offset.x() << setw(20) << setiosflags(ios::fixed) << setprecision(4) << centerPointChains[i][j].l_points[1] + mycloud.offset.y() << setw(20) << setiosflags(ios::fixed) << setprecision(4) << centerPointChains[i][j].l_points[2] + mycloud.offset.z()
					<< setw(20) << setiosflags(ios::fixed) << setprecision(4) << centerPointChains[i][j].r_points[0] + mycloud.offset.x() << setw(20) << setiosflags(ios::fixed) << setprecision(4) << centerPointChains[i][j].r_points[1] + mycloud.offset.y() << setw(20) << setiosflags(ios::fixed) << setprecision(4) << centerPointChains[i][j].r_points[2] + mycloud.offset.z()
					<< setw(20) << setiosflags(ios::fixed) << setprecision(4) << centerPointChains[i][j].points[0] + mycloud.offset.x() << setw(20) << setiosflags(ios::fixed) << setprecision(4) << centerPointChains[i][j].points[1] + mycloud.offset.y() << setw(20) << setiosflags(ios::fixed) << setprecision(4) << centerPointChains[i][j].points[2] + mycloud.offset.z()
					<< endl;
			}
			out_trainCenter_1.close();
		}
	}
	else
		return;
	trainCenterPt.clear();
	sub_trainCenterPt.clear();
	QMessageBox::information(NULL, "", "轨道中线保存完成！");
}

void::trainStation_::saveSwitchCenterPoints()
{
    renderWidget_->removeShape("clicked_points_cross");

    for (int i = 0; i < differentRailCenterPoints.size(); i++)
    {
        MyCloudPtr newPcd;
        newPcd.reset(new MyCloud);
        for (int j = 0; j < differentRailCenterPoints[i].size(); j++)
        {
            PointT P;
            P.x = differentRailCenterPoints[i][j].points[0];
            P.y = differentRailCenterPoints[i][j].points[1];
            P.z = differentRailCenterPoints[i][j].points[2];
            newPcd->cloud->points.push_back(P);
        }
        newPcd->toPointCloudGL();
        newPcd->setName("rail" + QString::number(i));
        QColor color_;
        color_ = Qt::yellow;
        Eigen::Vector4i singleColor(color_.red(), color_.green(), color_.blue(), 255);
        newPcd->setSingleColor(singleColor);
        newPcd->setAttributeMode(RENDER_COLOR_MODE::COLOR_FROM_SINGLE);
        renderWidget_->removePointCloud("rail" + QString::number(i));
        renderWidget_->addPointCloud(newPcd, false);
    }

    QString desktop_path = QStandardPaths::writableLocation(QStandardPaths::DesktopLocation);//获取桌面路径
    QString folderPath = desktop_path + QDir::separator() + "SwitchCenterPts_File";
    QDir folderDir(folderPath);
    if (folderDir.exists()) {
        qDebug() << "文件夹已存在：" << folderPath;
        // 清空文件夹内容
        clearFolder1(folderPath);
        qDebug() << "文件夹内容已清空。";
    }
    else {
        // 创建文件夹
        if (folderDir.mkpath(folderPath)) {
            qDebug() << "文件夹创建成功：" << folderPath;
        }
        else {
            qWarning() << "无法创建文件夹：" << folderPath;
        }
    }

    QString excel_path_3 = folderPath + "/SwitchCenterPts" ".txt";//设置文件路径、名、格式
    ofstream out_trainCenter3(excel_path_3.toStdString());
    for (int i = 0; i < switchCenterPoints.size(); i++)
    {
        out_trainCenter3 << setiosflags(ios::fixed) << setprecision(2) << switchCenterPoints[i].dis
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << switchCenterPoints[i].points[0] + mycloud.offset.x() << setw(20) << setiosflags(ios::fixed) << setprecision(4) << switchCenterPoints[i].points[1] + mycloud.offset.y() << setw(20) << setiosflags(ios::fixed) << setprecision(4) << switchCenterPoints[i].points[2] + mycloud.offset.z()
            << endl;
    }
    out_trainCenter3.close();
    QMessageBox::information(NULL, "", "岔心保存完成!");

    switchCenterPoints.clear();
}

void trainStation_::segment()
{
    PointCloudT::Ptr outCloud(new PointCloudT);
    selectPointsClouds_polygon(*outCloud);

    WorktrainStation2* woker = new WorktrainStation2;
     

    pcl::copyPointCloud(*outCloud, woker->cloud);
   
    pcl::copyPointCloud(*selectPickPoints, woker->selectPoints);
     
    woker->inver = ui->checkBox_2->checkState();
    woker->trainStation = this;
    WidgetProgress dlg(this);
    dlg.set_timeBuff(900);
    dlg.set_work(woker);
    dlg.exec();

    pcl::copyPointCloud(woker->outCloud, outPointCloud);

    delete woker;

    outPointCloud += restPointCloud;
    pcl::copyPointCloud(outPointCloud, cloud_return);
    pcl::copyPointCloud(outPointCloud, *mycloud.cloud);
    //std::shared_ptr<PointCloud> pcd(new PointCloud);
   
   

}

void trainStation_::segment_by_property()
{
    // Z 轴裁剪
    emit checkEditClouds();
    
    pcl::PointCloud<pcl::PointXYZRGBA>::Ptr cloud_fliter(new pcl::PointCloud<pcl::PointXYZRGBA>);
    float minZ = renderWidget_->getProgressiveRenderMap().at(MyTool::toQString(mycloud.cloudId))->getCurrentPcd()->getminZ();
    float maxZ = renderWidget_->getProgressiveRenderMap().at(MyTool::toQString(mycloud.cloudId))->getCurrentPcd()->getmaxZ();
    pcl::PassThrough<PointT> pass;
    pass.setInputCloud(mycloud.cloud);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(minZ, maxZ);
    pass.setNegative(false);
    pass.filter(*cloud_fliter);
    pcl::PointCloud<pcl::PointXYZI> ff;
    pcl::copyPointCloud(*cloud_fliter, ff);

    emit viewfinish(ff, (int)(10));
}

void trainStation_::paintEvent(QPaintEvent* event)
{
	int count = ui->comboBox->count();
    int countt = ui->comboBox_2->count();
	QPixmap pix(16, 16);
	QPainter painter(&pix);
	for (int i = 0; i < count; i++) {
        QColor color = lineActor_vec[i].second;
		painter.fillRect(0, 0, 16, 16, color);
		ui->comboBox->setItemIcon(i, QIcon(pix));
	}
    for (int i = 0; i < countt; i++) {
        QColor color = lineActor_vec[i].second;
        painter.fillRect(0, 0, 16, 16, color);
        ui->comboBox_2->setItemIcon(i, QIcon(pix));
    }

    QDialog::paintEvent(event);
}

/// <summary>
/// 轨道线路模块 
/// </summary>

void trainStation_::InputData()
{
    mycloud.cloud.reset(new PointCloudT);
    
    ui->selectSeedPointsBtn->setEnabled(true);
    ui->insertPointBtn->setEnabled(true);
    ui->byhandsBtn->setEnabled(true);
    ui->conformBtn_1->setEnabled(true);
    ui->segmentBtn_2Btn->setEnabled(true);
    ui->BackBtn->setEnabled(true);
    ui->conformBtn_2->setEnabled(true);
    ui->insertPointBtn_6->setEnabled(true);
    ui->insertPointBtn_7->setEnabled(true);
    ui->insertPointBtn_5->setEnabled(true);
    ui->pushButton_8->setEnabled(true);
    ui->insertPointBtn_2->setEnabled(true);
    /*ui->insertPointBtn_3->setEnabled(false);*/
    ui->insertPointBtn_4->setEnabled(true);

    ui->openFile->setEnabled(false);
    ui->openFile_2->setEnabled(false);
    ui->generateSection1_2->setEnabled(false);
    ui->generateSection1->setEnabled(false);
    ui->pushButton_3->setEnabled(false);
    ui->pushButton->setEnabled(false);
    ui->pushButton_9->setEnabled(false);
    ui->pushButton_7->setEnabled(false);
    ui->pushButton_6->setEnabled(false);
    ui->pushButton_5->setEnabled(false);
    ui->pushButton_4->setEnabled(false);
    ui->pushButton_2->setEnabled(false);
    ui->pushButton_10->setEnabled(false);

    emit checkEditClouds();
    if (mycloud.cloud->points.size() < 1)
    {
        QMessageBox::information(this, tr("Error"), tr("No point is selected."));
        return;
    }

    pointsFORpolyline.reset(new PointCloudT);
    seedPointClouds.resize(0);
    seedPointClouds.clear();
    insertOnce = false;

    midLineActor.first.reset(new pcl::PointCloud<pcl::PointXYZ>);

    seedPoint.x = NAN, seedPoint.y = NAN, seedPoint.z = NAN;

    WorktrainStation0* woker = new WorktrainStation0;

    woker->cloud = mycloud;
    woker->trainStation = this;
    WidgetProgress dlg(this);
    dlg.set_timeBuff(450);
    dlg.set_work(woker);
    dlg.exec();

    mycloud = woker->cloud;
    std::cout << mycloud.offset.x() << "  " << mycloud.offset.y() << endl;
}

void trainStation_::extractTrackClouds()
{
    cloud_return.resize(0);
    cloud_return.clear();
    pcl::copyPointCloud(*mycloud.cloud, cloud_return);

    WorktrainStation3* woker = new WorktrainStation3;
    
    pcl::copyPointCloud(cloud_return, woker->cloud_return);
    


    woker->trainStation = this;
    WidgetProgress dlg(this);
    dlg.set_timeBuff(2000);
    dlg.set_work(woker);
    dlg.exec();


    pcl::copyPointCloud(woker->cloud_return, cloud_return);
     
    emit viewfinish(cloud_return, (int)8);
}

void trainStation_::extractTrackClouds_in_2d(pcl::PointCloud<pcl::PointXYZI> & cloud)
{
    XG::modularFunction mfn;

    mfn.downSample(cloud, 0.02);

    pcl::PointCloud<pcl::PointXYZI> cloud2d;
    pcl::copyPointCloud(cloud, cloud2d);
    mfn.transform3dT2d(cloud2d);

    pcl::search::KdTree<pcl::PointXYZI>::Ptr tree2d(new pcl::search::KdTree<pcl::PointXYZI>);
    tree2d->setInputCloud(cloud2d.makeShared());

    vector<int> jug(cloud2d.points.size(), 0);
    for (int i = 0; i < cloud2d.points.size(); i++)
    {
        if (jug[i] == 0)
        {
            jug[i] = -1;
        }
        else
        {
            continue;
        }
        vector<int> idx;
        vector<float> sqt;
        tree2d->radiusSearch(cloud2d.points[i], 0.1, idx, sqt);
        float d = mfn.getMaxDiff(cloud, idx, "z");
        if (d < 0.5)
        {
            for (int j = 0; j < idx.size(); j++)
            {
                jug[idx[j]] = 1;
            }
        }
        else
        {
            float minZ = mfn.getMinZ(cloud, idx);
            int sum = 0; 
            float a = minZ + 5;
            float b = minZ + 1;
            bool run = true;
            for (int j = 0; j < idx.size(); j++)
            {
                if (cloud.points[idx[j]].z > b && cloud.points[idx[j]].z < a)
                {
                    sum += 1;
                }
                if (sum >= 2)
                {
                    run = false;
                    break;
                }
            }

            if (run)
            {
                for (int j = 0; j < idx.size(); j++)
                {
                    jug[idx[j]] = 1;
                }

            }
            else
            {
                for (int j = 0; j < idx.size(); j++)
                {
                    jug[idx[j]] = -1;
                }
            }
        }
    
        
    }
    vector<int> idt;
    for (int i = 0; i < jug.size(); i++)
    {
        if (jug[i] == 1)
        {
            idt.emplace_back(i);
        }
    }
    pcl::copyPointCloud(cloud, idt, cloud2d);
    pcl::copyPointCloud(cloud2d, cloud);
}

void trainStation_::moveOutNoice()
{
    cloud_return.resize(0);
    cloud_return.clear();
    pcl::copyPointCloud(*mycloud.cloud, cloud_return);

    WorktrainStation4* woker = new WorktrainStation4;

    pcl::copyPointCloud(cloud_return, woker->cloud_return);

    woker->trainStation = this;
    WidgetProgress dlg(this);
    dlg.set_timeBuff(300);
    dlg.set_work(woker);
    dlg.exec();

    pcl::copyPointCloud(woker->cloud_return, cloud_return);

    emit viewfinish(cloud_return, int(8));

}

void trainStation_::selectSeed()
{
    this->disconnect(viewerEvent_callback);
    seed_points.clear();
    if (trainCenterPt.size() > 0)
    {
        int trainCenterPt_num = trainCenterPt.size();
        seed_points.clear();
        PointT p1, p2;
        p1.x = trainCenterPt[trainCenterPt_num - 1][0][0] /*- mycloud.offset.x()*/;
        p1.y = trainCenterPt[trainCenterPt_num - 1][0][1] /*- mycloud.offset.y()*/;
        p1.z = trainCenterPt[trainCenterPt_num - 1][0][2];
        seed_points.push_back(p1);
        p2.x = trainCenterPt[trainCenterPt_num - 1][1][0] /*- mycloud.offset.x()*/;
        p2.y = trainCenterPt[trainCenterPt_num - 1][1][1] /*- mycloud.offset.y()*/;
        p2.z = trainCenterPt[trainCenterPt_num - 1][1][2];
        seed_points.push_back(p2);
    }

	seedPointClouds.points.resize(0);
	seedPointClouds.clear();
	renderWidget_->toolManager->changeTool(PickPointTool);
	viewerEvent_callback = connect(renderWidget_->toolPick.get(), &ToolPick::pickPointCallback, this, &trainStation_::callBack_seedPointSelect, Qt::UniqueConnection);

	/*renderWidget_->removeShape("polyline_points");*/
	/*renderWidget_->removeShape("clicked_points");*/
    
	/*if (pointsFORpolyline->points.size() > 0)
	{
		pcl::PointCloud<pcl::PointXYZ>::Ptr renderPoints(new pcl::PointCloud<pcl::PointXYZ>);
		pcl::copyPointCloud(*pointsFORpolyline, *renderPoints);
		renderWidget_->addPoints(renderPoints, "polyline_points", 176, 255, 0, 6);
	}*/
}

vector<Vector3d> trainStation_::optimize(vector<vector<Vector3d>> points_segments)
{
    vector<Vector3d> optimize_points;
    vector<vector<Vector3d>> segment_optimize_points;
    //输入为按y从小到大排序且带标签的点段
    Solvepara solvepara;
    Vector3d mean_coor;
    vector<vector<double> > u_init, u_medi, u_rst;
    vector<Vector3d> start_points;
    int segment_number = points_segments.size();
    cout << "segment_number:" << segment_number << endl;
    //首先对u和para初始化
    for (int i = 0; i < segment_number; i++)
    {
        start_points.push_back(points_segments[i][0]);
        vector<double> u_init_i;
        u_init_i.push_back(0);
        double dis_sum_i = 0;
        for (int j = 1; j < points_segments[i].size(); j++)
        {
            double dis = sqrt((points_segments[i][j][0] - points_segments[i][j - 1][0]) * (points_segments[i][j][0] - points_segments[i][j - 1][0]) + (points_segments[i][j][1] - points_segments[i][j - 1][1]) * (points_segments[i][j][1] - points_segments[i][j - 1][1]));
            dis_sum_i += dis;
            u_init_i.push_back(dis_sum_i);
        }
        u_init.push_back(u_init_i);
    }
    std::cout << "segment_number:" << segment_number << endl;
    //ofstream ofs_src("xyz_src.txt");
    //ofs_src.precision(12);
    //for (int i = 0; i < segment_number; i++)
    //{
    //    for (int j = 0; j < points_segments[i].size(); j++)
    //    {
    //        ofs_src << "x:" << points_segments[i][j][0] << "   " << "y:" << points_segments[i][j][1] << endl;
    //    }
    //}
    //ofs_src.close();
    //cout << "segment_number:" << segment_number << endl;

    // 曲线参数迭代初值
    vector<Vector3d> greek_init(segment_number), greek_medi, greek_rst;
    vector<Vector2d> greek_v_init(segment_number), greek_v_medi, greek_v_rst;
    vector<double> output_rmse;
    clock_t start, end;
    start = clock();

    u_medi = u_init; greek_medi = greek_init; greek_v_medi = greek_v_init;

    for (int major_iter = 0; major_iter < 1; major_iter++)
    {
        solvepara.panel_.major_iter_num = major_iter + 1; // 告诉优化器这是第几次循环
        solvepara.solveParaByFixedU(u_medi, greek_medi, greek_v_medi, points_segments, greek_rst, greek_v_rst);
        greek_medi = greek_rst; greek_v_medi = greek_v_rst;
        solvepara.solveUByFixedPara(u_medi, greek_medi, greek_v_medi, points_segments, u_rst,output_rmse);
        u_medi = u_rst;
    }

    end = clock();
    std::cout << endl << "Total time:" << (double)(end - start) / CLOCKS_PER_SEC << "s" << endl; //s为单位

    Display display;
    const string output_shape = "curve_vec_100.shp";
    display.generateShapeByGreek(output_shape, u_medi, greek_medi, greek_v_rst, start_points, mean_coor, optimize_points, segment_optimize_points);
    

    ofstream out_txt_file_1;
    out_txt_file_1.open("diff.txt", ios::out | ios::trunc);

    vector<int> flag;
    Vector3d normal1, normal2;
    for (int i = 0; i < solvepara.out_points.size()-1; i++)
    {
        normal1[0] = -(solvepara.input_points[i][0] - solvepara.out_points[i][0]);
        normal1[1] = -(solvepara.input_points[i][1] - solvepara.out_points[i][1]);
        normal2[0] = (solvepara.input_points[i+1][0] - solvepara.input_points[i][0]);
        normal2[1] = (solvepara.input_points[i+1][1] - solvepara.input_points[i][1]);
        double cross = normal2[0] * normal1[1] - normal2[1] * normal1[0];
        if (cross > 0)
        {
            flag.push_back(1);
        }
        else
        {
            flag.push_back(-1);
        }
    }
    normal1[0] = -(solvepara.input_points[solvepara.out_points.size() - 1][0] - solvepara.out_points[solvepara.out_points.size() - 1][0]);
    normal1[1] = -(solvepara.input_points[solvepara.out_points.size() - 1][1] - solvepara.out_points[solvepara.out_points.size() - 1][1]);
    normal2[0] = (solvepara.input_points[solvepara.out_points.size() - 1 ][0] - solvepara.out_points[solvepara.out_points.size() - 2][0]);
    normal2[1] = (solvepara.input_points[solvepara.out_points.size() - 1][1] - solvepara.out_points[solvepara.out_points.size() - 2][1]);
    double cross = normal2[0] * normal1[1] - normal2[1] * normal1[0];
    if (cross > 0)
    {
        flag.push_back(1);
    }
    else
    {
        flag.push_back(-1);
    }

    for (int i = 0; i < solvepara.out_points.size(); i++)
    {
        out_txt_file_1 << "K" << setiosflags(ios::fixed) << setprecision(0) << stakeID_distance[i][0] << "+" << setiosflags(ios::fixed) << setprecision(2) << stakeID_distance[i][1]
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << solvepara.input_points[i][0] + mycloud.offset.x() << setw(20) << setiosflags(ios::fixed) << setprecision(4) << solvepara.input_points[i][1] + mycloud.offset.y() << setw(20) << setiosflags(ios::fixed) << setprecision(4) << solvepara.input_points[i][2] + mycloud.offset.z()
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << solvepara.out_points[i][0] + mycloud.offset.x() << setw(20) << setiosflags(ios::fixed) << setprecision(4) << solvepara.out_points[i][1] + mycloud.offset.y() << setw(20) << setiosflags(ios::fixed) << setprecision(4) << solvepara.out_points[i][2] + mycloud.offset.z()
            << setw(20) << setiosflags(ios::fixed) << setprecision(4)<<flag[i]*sqrt((solvepara.input_points[i][0]- solvepara.out_points[i][0])* (solvepara.input_points[i][0] - solvepara.out_points[i][0])+ (solvepara.input_points[i][1] - solvepara.out_points[i][1]) * (solvepara.input_points[i][1] - solvepara.out_points[i][1]))
            << endl;
    }
    out_txt_file_1.close();

	ofstream out_txt_file;
	out_txt_file.open("railwayAlignmentPar.txt", ios::out | ios::trunc);
	for (int i = 0; i < u_medi.size(); i++)
	{
		out_txt_file << "K" << setiosflags(ios::fixed) << setprecision(0) << K_Dis[i][0][0] << "+" << setiosflags(ios::fixed) << setprecision(2) << K_Dis[i][0][1] << ","
			<< "K" << setiosflags(ios::fixed) << setprecision(0) << K_Dis[i][1][0] << "+" << setiosflags(ios::fixed) << setprecision(2) << K_Dis[i][1][1] << ","
			<< setiosflags(ios::fixed) << setprecision(6) << greek_medi[i][0] << "," << setiosflags(ios::fixed) << setprecision(6) << greek_medi[i][1] << ","
			<< setiosflags(ios::fixed) << setprecision(6) << greek_medi[i][2] << "," << railwayAlignmentsName[i] << "," << output_rmse[i] << endl;
	}
	out_txt_file.close();


    std::cout << endl << "process complete" << endl;
    return optimize_points;
}

inline bool compPointByX(const Vector3d& a, const Vector3d& b)
{
    if (a(0) < b(0))
        return true;
    else
        return false;
}

vector<Vector3d> trainStation_::optimize_single(vector<Vector3d> points_segments)
{
    vector<Vector3d> optimize_points;
    pcl::PointCloud<PointT>::Ptr clouds_track(new pcl::PointCloud<PointT>);
    clouds_track->width = points_segments.size();
    clouds_track->height = 1;
    clouds_track->resize(points_segments.size());
    for (long j = 0; j < points_segments.size(); j++)
    {
        clouds_track->points[j].x = points_segments[j][0];
        clouds_track->points[j].y = points_segments[j][1];
        clouds_track->points[j].z = 0;
    }
    pcl::KdTreeFLANN<PointT>kdtree_3;
    kdtree_3.setInputCloud(clouds_track);
    // 在半径r内搜索近邻
    std::vector<int> pointIdxRadiusSearch_3;
    std::vector<float> pointRadiusSquaredDistance_3;
    double radius_3 = 3.0;
    int id = 1;
    int count = 0;
 
    std::sort(points_segments.begin(), points_segments.end(), compPointByY);

    int step = 0;
    for (long i = 0; i < points_segments[0].size();i+=step)
    {
        
        vector<Vector3d> point;
        PointT searchPoint2;
        searchPoint2.x = points_segments[i][0];
        searchPoint2.y = points_segments[i][1];
        searchPoint2.z = 0;
        if (kdtree_3.radiusSearch(searchPoint2, radius_3, pointIdxRadiusSearch_3, pointRadiusSquaredDistance_3) > 0)
        {
            std::cout << i << endl;
            double sum_x = 0;
            double sum_y = 0;
            for (int j = 0; j < pointIdxRadiusSearch_3.size(); j++)
            {
                point.push_back(points_segments[pointIdxRadiusSearch_3[j]]);
                sum_x += points_segments[pointIdxRadiusSearch_3[j]][0];
                sum_y += points_segments[pointIdxRadiusSearch_3[j]][1];
            }
            std::sort(point.begin(), point.end(), compPointByY);
            double x0 = sum_x / pointIdxRadiusSearch_3.size();
            double y0 = sum_y / pointIdxRadiusSearch_3.size();
            double k = (point[point.size() - 1][1] - point[0][1]) / (point[point.size() - 1][0] - point[0][0] + 0.0000000000001);
            double b = y0 - k * x0;
            std::sort(point.begin(), point.end(), compPointByX);
            Vector3d p;
            for (double x = point[0][0]; x < point[point.size() - 1][0]; x += 0.001)
            {
                step++;
                p[0] = x;
                p[1] = k * x + b;
                p[2] = 0;
                optimize_points.push_back(p);
            }
        }
    }

    return optimize_points;
}

inline vector<double> calculateCurve(vector<Vector3d> points, vector<int>& flags,int step)
{
	vector<double> cur;
	int count = 0;
	for (int i = step; i < points.size() - step; i++)
	{
		float dx1 = points[i][0] - points[i - step][0];
		float dy1 = points[i][1] - points[i - step][1];
		float dx2 = points[i + step][0] - points[i][0];
		float dy2 = points[i + step][1] - points[i][1];
		double k1 = dx1 / (dy1 + 0.0000000001);
		double k2 = dx2 / (dy2 + 0.0000000001);
		double am1 = atan(k1);
		double am2 = atan(k2);
		double len = sqrt(dx1 * dx1 + dy1 * dy1) + sqrt(dx2 * dx2 + dy2 * dy2);
		double c = abs(am2 - am1) / len;
		count++;
		cur.push_back(c);
	}
	vector<double> cur_mean;
	ofstream out_cur("cur.txt");
	for (int i = 0; i < cur.size(); i++)
	{
		double sum = 0;
		double count = 0;
		for (int j = 0; j < 50; j++)
		{
			if ((i + j) < cur.size())
			{
				sum += cur[i + j];
				count++;
			}
			if ((i - j) >= 0)
			{
				sum += cur[i - j];
				count++;
			}
		}
		cur_mean.push_back(sum / count);
		out_cur << (sum / count)*10000 << endl;
	}
	cur = cur_mean;
	out_cur.close();

	for (int i = step; i < points.size() - step; i++)
	{
		if (cur[i - step] < 0.0001)
			flags[i] = 1;
	}
	for (int i = 0; i < step; i++)
	{
		flags[i] = flags[step];
	}
	for (int i = points.size() - step; i < points.size(); i++)
	{
		flags[i] = flags[points.size() - step - 1];
	}
	return cur;
}

inline vector<double> calculateGradient(vector<Vector3d> points, vector<int>& flags, int step)
{
    vector<double> cur;
    int count = 0;
    for (int i = step; i < points.size() - step; i++)
    {
        double dx = points[i + step][0] - points[i - step][0];
        double dy = points[i + step][1] - points[i - step][1];
        count++;
        double k = dx / (dy + 0.0000000001);
        cur.push_back(k);
    }
    vector<double> cur_mean;
    ofstream out_cur("c_gradient.txt");
    for (int i = 0; i < cur.size(); i++)
    {
        double sum = 0;
        double count = 0;
        for (int j = 0; j < 50; j++)
        {
            if ((i + j) < cur.size())
            {
                sum += cur[i + j];
                count++;
            }
            if ((i - j) >= 0)
            {
                sum += cur[i - j];
                count++;
            }
        }
        cur_mean.push_back(sum / count);
        out_cur << (sum / count) << endl;
    }
    cur = cur_mean;
    out_cur.close();

    for (int i = step; i < points.size() - step; i++)
    {
        if (cur[i - step] < 0.0001)
            flags[i] = 1;
    }
    for (int i = 0; i < step; i++)
    {
        flags[i] = flags[step];
    }
    for (int i = points.size() - step; i < points.size(); i++)
    {
        flags[i] = flags[points.size() - step - 1];
    }
    return cur;
}

vector<vector<Vector3d>> trainStation_::segmentPoints(vector<Vector3d> points)
{
    vector<vector<Vector3d>> points_segments;
    vector<int> flags_;
    vector<int> flags_k;
    vector<double> cur;
    vector<double> cur_k;
    flags_.resize(points.size());
    
    cur = calculateCurve(points, flags_,100);

    flags_k.resize(cur.size());
    vector<Vector3d> cur_points;
    for (int i = 0; i < cur.size(); i++)
    {
        Vector3d c_p;
        c_p[0] = i;
        c_p[1] = cur[i];
        c_p[2] = 0;
        cur_points.push_back(c_p);
    }
    cur_k = calculateGradient(cur_points, flags_k,50);

    ofstream out_flags1("flags_1.txt");
    for (int i = 0; i < flags_.size(); i++)
    {
        out_flags1 << flags_[i] << endl;
    }
    out_flags1.close();

    ofstream out_flagsk("flags_k.txt");
    for (int i = 0; i < flags_k.size(); i++)
    {
        out_flagsk << flags_k[i] << endl;
    }
    out_flagsk.close();

    vector<vector<Vector3d>> line_spiral_points;
    vector<vector<int>> flags_local;
    vector<Vector3d> line_spiral_point;
    vector<int> flag_local;
    Vector3d point;
    int flag = 0;
    if (flags_[0] != 1)
    {
        point[0] = points[0][0];
        point[1] = points[0][1];
        point[2] = points[0][2];
        flag = 0;//在原始点云中的index
        line_spiral_point.push_back(point);
        flag_local.push_back(flag);
    }
    for (int i = 1; i < points.size(); i++)
    {
        if (flags_[i] != 1)
        {
            point[0] = points[i][0];
            point[1] = points[i][1];
            point[2] = points[i][2];
            flag = i;//在原始点云中的index
            line_spiral_point.push_back(point);
            flag_local.push_back(flag);
        }
        if (flags_[i] == 1 && flags_[i] != flags_[i - 1])
        {
            line_spiral_points.push_back(line_spiral_point);
            flags_local.push_back(flag_local);
            flag_local.clear();
            line_spiral_point.clear();
        }
    }
    if (line_spiral_point.size() > 20)
    {
        line_spiral_points.push_back(line_spiral_point);
        flags_local.push_back(flag_local);
    }

    ofstream out_flags("flags_.txt");
    for (int i = 0; i < flags_.size(); i++)
    {
        out_flags << flags_[i] << endl;
    }
    out_flags.close();
    flags_.clear();
    flags_.resize(points.size());
    std::cout << "line_spiral_points.size():" << line_spiral_points.size() << endl;
    for (int i = 0; i < line_spiral_points.size(); i++)
    {
        segmentCircle(line_spiral_points[i], flags_, 0.05, flags_local[i]);
    }

    line_spiral_points.clear();
    flags_local.clear();
    line_spiral_point.clear();
    flag_local.clear();

    if (flags_[0] != 1)
    {
        point[0] = points[0][0];
        point[1] = points[0][1];
        point[2] = points[0][2];
        flag = 0;//在原始点云中的index
        line_spiral_point.push_back(point);
        flag_local.push_back(flag);
    }
    for (int i = 1; i < points.size(); i++)
    {
        if (flags_[i] != 1)
        {
            point[0] = points[i][0];
            point[1] = points[i][1];
            point[2] = points[i][2];
            flag = i;//在原始点云中的index
            line_spiral_point.push_back(point);
            flag_local.push_back(flag);
        }
        if (flags_[i] == 1 && flags_[i] != flags_[i - 1])
        {
            line_spiral_points.push_back(line_spiral_point);
            flags_local.push_back(flag_local);
            flag_local.clear();
            line_spiral_point.clear();
        }
    }
    if (line_spiral_point.size() > 20)
    {
        line_spiral_points.push_back(line_spiral_point);
        flags_local.push_back(flag_local);
    }
    std::cout << "line_spiral_points.size():" << line_spiral_points.size() << std::endl;
    for (int i = 0; i < line_spiral_points.size(); i++)
    {
        segmentLine(line_spiral_points[i], flags_, 0.05, flags_local[i]);
    }

    ofstream outFlags("flags.txt");
    for (int i = 0; i < flags_.size(); i++)
    {
        outFlags << flags_[i] << endl;
    }
    outFlags.close();

    vector<Vector3d> points_segment;//生成点链段，作为拟合的输入
    vector<int> flag_k_dis;//记录各线形分段处的点号
    points_segment.push_back(points[0]);
    flag_k_dis.push_back(0);
    for (long i = 1; i < points.size(); i++)
    {
       /* qDebug() << "flag[i]:" << flags_[i] << endl;*/
        if (flags_[i] != flags_[i - 1] && points_segment.size() > 20)
        {
            points_segments.push_back(points_segment);
            flag_k_dis.push_back(i);
            if (flags_[i - 1] == 1)
                railwayAlignmentsName.push_back("arc");
            if (flags_[i - 1] == 2)
                railwayAlignmentsName.push_back("line");
            if (flags_[i - 1] == 0)
                railwayAlignmentsName.push_back("spiral");
            points_segment.clear();
        }
        points_segment.push_back(points[i]);
    }

    if (points_segment.size() > 20)
    {
        if (flags_[flags_.size() - 1] == 1)
            railwayAlignmentsName.push_back("arc");
        if (flags_[flags_.size() - 1] == 2)
            railwayAlignmentsName.push_back("line");
        if (flags_[flags_.size() - 1] == 0)
            railwayAlignmentsName.push_back("spiral");
        points_segments.push_back(points_segment);
        flag_k_dis.push_back(points.size() - 1);
    }

    if (stakeID_distance.size() == 0)
    {
        for (int i = 0; i < points.size(); i++)
        {
            Vector3d point;
            point[0] = 0;
            point[1] = 1;
            point[2] = 2;
            stakeID_distance.push_back(point);
        }
    }

    for (int i = 1; i < flag_k_dis.size(); i++)
    {
        vector<Vector3d> k_dis;
        Vector3d k_d;
        k_d[0] = stakeID_distance[flag_k_dis[i - 1]][0];
        k_d[1] = stakeID_distance[flag_k_dis[i - 1]][1];
        k_dis.push_back(k_d);
        k_d[0] = stakeID_distance[flag_k_dis[i]][0];
        k_d[1] = stakeID_distance[flag_k_dis[i]][1];
        k_dis.push_back(k_d);
        K_Dis.push_back(k_dis);
    }

    /*PointCloudT::Ptr cloud(new PointCloudT);
    for (int i = 0; i < points_segments.size(); i++)
    {
        cloud->resize(points_segments[i].size());
        for (int j = 0; j < points_segments[i].size(); j++)
        {
            cloud->points[j].x = points_segments[i][j][0];
            cloud->points[j].y = points_segments[i][j][1];
            cloud->points[j].z = points_segments[i][j][2];
        }
        string path = "points_segments_1234" + to_string(i) + ".pcd";
        pcl::io::savePCDFileASCII(path, *cloud);
        cloud->clear();
    }*/

    ofstream out_txt_file1;
    out_txt_file1.open("railwayAlignmentPar5.txt", ios::out | ios::trunc);
    for (int i = 0; i < points_segments.size(); i++)
    {
        int i_num = points_segments[i].size();
        out_txt_file1
            << setiosflags(ios::fixed) << setprecision(4) << points_segments[i][0][0] << " "
            << setiosflags(ios::fixed) << setprecision(4) << points_segments[i][0][1] << " "
            << setiosflags(ios::fixed) << setprecision(4) << points_segments[i][0][2] << " "
            << setiosflags(ios::fixed) << setprecision(4) << points_segments[i][i_num - 1][0] << " "
            << setiosflags(ios::fixed) << setprecision(4) << points_segments[i][i_num - 1][1] << " "
            << setiosflags(ios::fixed) << setprecision(4) << points_segments[i][i_num - 1][2] << " "
            << endl;
    }
    out_txt_file1.close();
    return points_segments;
}

vector<vector<Vector3d>> trainStation_::segmentPoints(vector<Vector3d> points, bool inOrder)
{
    vector<vector<Vector3d>> points_segments;
    if (!inOrder)
    {
        std::sort(points.begin(), points.end(), compPointByY);
    }

    qDebug() << "开始轨道中心点分割";

    QVector<QVector3D> point;
    QVector3D point_xyz;
    QVector3D point_rgb;
    point_xyz[0] = points[0][0];
    point_xyz[1] = points[0][1];
    point_xyz[2] = points[0][2];
    point_rgb[0] = 0;
    point_rgb[1] = 255;
    point_rgb[2] = 0;
    point.push_back(point_xyz);
    point.push_back(point_rgb);

    QVector<QVector<QVector3D>> data;
    data.push_back(point);

    double roads_length = 0;

    for (int i = 1; i < points.size(); i++)//生成离散有序点链
    {
        point_xyz[0] = points[i][0];
        point_xyz[1] = points[i][1];
        point_xyz[2] = points[i][2];
        point_rgb[0] = 0;
        point_rgb[1] = 255;
        point_rgb[2] = 0;
        /* qDebug() << "x:" << points[i][0] << "  y:" << points[i][1] << "  z:" << points[i][2] << endl;*/
        point.push_back(point_xyz);
        point.push_back(point_rgb);
        data.push_back(point);

        point.clear();
    }

    qDebug() << "roads_length：" << roads_length << endl;

    roads_length = 0;
    for (int i = 1; i < data.size(); i++)
    {
        double set_length = sqrt((data[i][0][0] - data[i - 1][0][0]) * (data[i][0][0] - data[i - 1][0][0]) + (data[i][0][1] - data[i - 1][0][1]) * (data[i][0][1] - data[i - 1][0][1]));
        roads_length += set_length;
    }

    qDebug() << "roads_length：" << roads_length << endl;

    QVector<double> cur;
    int step = 100;
    int count1 = 0;
    int count2 = 0;
    int count3 = 0;
    vector<double> vector_1;
    vector<double> vector_2;
    vector<int> flags_;
    for (long i = 0; i < data.size(); i++)
    {
        flags_.push_back(0);
    }

    int count = 0;

    QVector<QVector<QVector3D>> line;
    QVector<QVector<QVector3D>> arc;
    QVector<QVector<QVector3D>> spiral;

    for (int i = step; i < data.size() - step; i++)
    {
        float dx1 = data[i][0][0] - data[i - step][0][0];
        float dy1 = data[i][0][1] - data[i - step][0][1];
        float dx2 = data[i + step][0][0] - data[i][0][0];
        float dy2 = data[i + step][0][1] - data[i][0][1];
        double k1 = dx1 / (dy1 + 0.0000000001);
        double k2 = dx2 / (dy2 + 0.0000000001);
        double am1 = atan(k1);
        double am2 = atan(k2);
        double len = sqrt(dx1 * dx1 + dy1 * dy1) + sqrt(dx2 * dx2 + dy2 * dy2);
        double c = abs(am2 - am1) / len;
        count++;
        vector_1.push_back(count);
        vector_2.push_back(c);
        /*qDebug() << "am1:" << am1 << "am2:" << am2<<"abs(am2 - am1):"<< abs(am2 - am1);*/

        if (c > 0.00055 && c < 0.00065)
        {
            data[i /*- step*/][1][0] = 255;
            data[i /*- step*/][1][1] = 0;
            data[i /*- step*/][1][2] = 0;
            flags_[i /*- step*/] = 2;//圆弧点
            count1++;
            arc.push_back(data[i /*- step*/]);
        }

        if (c < 0.00010)
        {
            data[i /*- step*/][1][0] = 255;
            data[i /*- step*/][1][1] = 255;
            data[i /*- step*/][1][2] = 0;
            flags_[i /*- step*/] = 1;//直线点
            count2++;
            line.push_back(data[i /*- step*/]);
        }

        if (c > 0.00010 && c < 00.00055 || c>0.00065)
        {
            spiral.push_back(data[i /*- step*/]);
            flags_[i /*- step*/] = 3;;
        }

        cur.push_back(c);
    }

    for (int i = 0; i < step; i++)
        flags_[i] = flags_[step];
    for (int i = data.size() - step; i < data.size(); i++)
        flags_[i] = flags_[data.size() - step - 1];

    vector<Eigen::Vector3d> points_segment;    //生成点链段，作为拟合的输入
    points_segment.push_back(points[0]);
    for (long i = 1; i < points.size(); i++)
    {
        if (flags_[i] != 0)
        {
            qDebug() << "flag[i]:" << flags_[i] << endl;
            if (flags_[i] != flags_[i - 1] && points_segment.size() > 30)
            {
                points_segments.push_back(points_segment);
                points_segment.clear();
            }
            points_segment.push_back(points[i]);
        }
    }
    points_segments.push_back(points_segment);
    qDebug() << "points_segments.size():" << points_segments.size() << endl;
    return points_segments;
}

void trainStation_::generateSamplePoint()
{
    if (!mycloud.KdTree_mycloud)
    {
        mycloud.KdTree_mycloud.reset(new pcl::search::KdTree<PointT>);
        mycloud.KdTree_mycloud->setInputCloud(mycloud.cloud);
    }

    PointT pt1, pt2;
    pcl::copyPoint(seedPointClouds.points[0], pt1);
    pcl::copyPoint(seedPointClouds.points[1], pt2);

	Eigen::Vector3f ref_direc;
	ref_direc << pt2.x - pt1.x, pt2.y - pt1.y, 0;

    if (trainCenterPt.size() == 0)
    {
        getMidPoint(pt1, mycloud, ref_direc);
        getMidPoint(pt2, mycloud, ref_direc);
    }
    ref_direc << pt2.x - pt1.x, pt2.y - pt1.y, 0;
    pcl::copyPoint(pt1, seedPointClouds.points[0]);
    pcl::copyPoint(pt2, seedPointClouds.points[1]);
 /*   *pointsFORpolyline += seedPointClouds;*/
    float r = 0;
    /*seedPointClouds.points[1] = seedPointClouds.points[0];*/
    for (int i = 1; i < seedPointClouds.points.size(); i++)
    {
        if (i+1 < seedPointClouds.points.size())
        {
            continue;
        }

        PointCloudT::Ptr cloud_(new PointCloudT);
        r = 1;
        bool togo = false;

        vector<int> idx;
        vector<float> sqt;

        PointT seedPoint = seedPointClouds[i];

        mycloud.KdTree_mycloud->radiusSearch(seedPoint, r, idx, sqt);

        if (idx.size() < 5)
            break;
        pcl::copyPointCloud(*mycloud.cloud, idx, *cloud_);

        PointCloudT::Ptr  center_points(new PointCloudT);

        getGrowingDerection_track(seedPointClouds[i], *cloud_, ref_direc, *center_points);
        Vector3d ref_dirc;
        if (center_points->points.size() > 0)
        {
            int seedPointClouds_points_num = seedPointClouds.points.size();
            ref_dirc[0] = seedPointClouds.points[seedPointClouds_points_num - 1].x - seedPointClouds.points[seedPointClouds_points_num - 2].x;
            ref_dirc[1] = seedPointClouds.points[seedPointClouds_points_num - 1].y - seedPointClouds.points[seedPointClouds_points_num - 2].y;
            for (int j = 0; j < center_points->points.size(); j++)
            {
                PointT ptn;
                ptn.x = center_points->points[j].x, ptn.y = center_points->points[j].y, ptn.z = center_points->points[j].z;
                /*getMidPoint(ptn, mycloud, ref_direc);*/
                if (abs(seedPointClouds.points[seedPointClouds_points_num - 1].z - ptn.z) > 0.1)
                {
                   /* ptn.x = seedPointClouds.points[seedPointClouds_points_num - 1].x + 1 * ref_dirc[0] / sqrt(ref_dirc[0] * ref_dirc[0] + ref_dirc[1] * ref_dirc[1]);
                    ptn.y = seedPointClouds.points[seedPointClouds_points_num - 1].y + 1 * ref_dirc[1] / sqrt(ref_dirc[0] * ref_dirc[0] + ref_dirc[1] * ref_dirc[1]);*/
                    ptn.z = seedPointClouds.points[seedPointClouds_points_num - 1].z;
                }
                seedPointClouds.points.emplace_back(ptn);
            }

            int a = seedPointClouds_points_num - 1;
            int b = seedPointClouds_points_num - 2;
            ref_direc << seedPointClouds.points[a].x - seedPointClouds.points[b].x, seedPointClouds.points[a].y - seedPointClouds.points[b].y, seedPointClouds.points[a].z - seedPointClouds.points[b].z;
        }
    }

    *pointsFORpolyline += seedPointClouds;

    pcl::PointCloud<pcl::PointXYZ>::Ptr renderPoints(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::copyPointCloud(*pointsFORpolyline, *renderPoints);

    /*std::string filename_track_spiral = "center_points.pcd";
    pcl::io::savePCDFileASCII(filename_track_spiral, *pointsFORpolyline);*/

    /*renderWidget_->removeShape("polyline_points");
    renderWidget_->addPoints(renderPoints, "polyline_points", 176, 255, 0, 16);*/
}

void trainStation_::generateSamplePointLine()//生成左轨点采样点
{
    left_train_sample.clear();
    pointsFORpolyline->points.clear();
    generateSamplePoint();
    for (int i = 0; i < pointsFORpolyline->points.size(); i++)
    {
        Vector3d p;
        p[0] = pointsFORpolyline->points[i].x;
        p[1] = pointsFORpolyline->points[i].y;
        p[2] = pointsFORpolyline->points[i].z;
        left_train_sample.push_back(p);
    }

    ///如果只在XOY平面内进行拟合，而不需要空间直线拟合，可以进行投影操作
   /* for (size_t i = 0; i < cloud->points.size(); i++)
    {
        cloud->points[i].z = 0;
    }*/

 //   QString excel_path_3 = "angleANDdistance.txt";//设置文件路径、名、格式
 //   ofstream out_trainCenter3(excel_path_3.toStdString());
 //   QString excel_path_4 = "angleANDdistance_adjust.txt";//设置文件路径、名、格式
 //   ofstream out_trainCenter4(excel_path_4.toStdString());

	Vector3f v_1;
	Vector3f v_2;
    Vector3f v_3;
    Vector3f v_4;
    vector < float > angles;
    vector<double> z_diff;
 //   /*************************检查生成点的平滑性***********************/
    for (int i = 1; i+1 < left_train_sample.size(); i++)
    {
        v_2[0] = left_train_sample[i][0] - left_train_sample[i-1][0];
        v_2[1] = left_train_sample[i][1] - left_train_sample[i-1][1];
        v_2[2] = left_train_sample[i][2] - left_train_sample[i-1][2];
        v_3[0] = left_train_sample[i + 1][0] - left_train_sample[i][0];
        v_3[1] = left_train_sample[i + 1][1] - left_train_sample[i][1];
        v_3[2] = left_train_sample[i + 1][2] - left_train_sample[i][2];
        
        if (v_2.dot(v_3) < 0)
            v_3 = -v_3;
        float ang2 = pcl::getAngle3D(v_2, v_3, true);
        angles.push_back(ang2);

        double z1 = left_train_sample[i][2] - left_train_sample[i - 1][2];
        double z2 = left_train_sample[i + 1][2] - left_train_sample[i][2];
        double z_d = (z1 * z2);
        z_diff.push_back(z_d);
    }

    for (int i = 1; i+1 < left_train_sample.size(); i++)
    {
        if (z_diff[i - 1] < 0)
        {
            /*left_train_sample[i][0] = (left_train_sample[i-1][0] + left_train_sample[i+1][0]) / 2;
            left_train_sample[i][1] = (left_train_sample[i-1][1] + left_train_sample[i+1][1]) / 2;*/
            left_train_sample[i][2] = (left_train_sample[i-1][2] + left_train_sample[i+1][2]) / 2;
        }
    }

   /* for (int i = 2; i < left_train_sample.size() - 2; i++)
    {
        if (angles[i] > 0.5)
        {
            int flag_before = 0;
            int flag_after = 0;
            for (int j = i-1; j >0; j--)
            {
                if (angles[j] > 0.5)
                {
                    flag_before = j;
                    break;
                }
            }
            for (int j = i+1; j < left_train_sample.size() - 2; j++)
            {
                if (angles[j] > 0.5)
                {
                    flag_after = j;
                    break;
                }
            }

            left_train_sample[i][0] = (left_train_sample[flag_before][0] + left_train_sample[flag_after][0]) / 2;
            left_train_sample[i][1] = (left_train_sample[flag_before][1] + left_train_sample[flag_after][1]) / 2;
            left_train_sample[i][2] = (left_train_sample[flag_before][2] + left_train_sample[flag_after][2]) / 2;
        }
    }*/
    /*out_trainCenter3.close();
    out_trainCenter4.close();*/

    //pointsFORpolyline->clear();
    //for (int i = 0; i < left_train_sample.size(); i++)
    //{
    //    PointT p;
    //    p.x = left_train_sample[i][0];
    //    p.y = left_train_sample[i][1];
    //    p.z = 0;
    //    pointsFORpolyline->push_back(p);
    //}

    //for (int i = 0; i < left_train_sample.size(); i++)
    //{
    //    pointsFORpolyline->clear();
    //    for (int j = i; j < i + 20; j++)
    //    {
    //        PointT p;
    //        p.x = left_train_sample[j][0];
    //        p.y = left_train_sample[j][1];
    //        p.z = 0;
    //        pointsFORpolyline->push_back(p);
    //    }
    //    pcl::SampleConsensusModelLine<PointT>::Ptr model_line(new pcl::SampleConsensusModelLine<PointT>(pointsFORpolyline));	//指定拟合点云与几何模型
    //    pcl::RandomSampleConsensus<PointT> ransac(model_line);	//创建随机采样一致性对象
    //    ransac.setDistanceThreshold(0.02);	//内点到模型的最大距离
    //    ransac.setMaxIterations(100000);		//最大迭代次数
    //    ransac.computeModel();				//执行RANSAC空间直线拟合
    //    Eigen::VectorXf coefficient;
    //    ransac.getModelCoefficients(coefficient);
    //    vector<int> inliers;				//存储内点索引的向量
    //    ransac.getInliers(inliers);			//提取内点对应的索引
    //    PointCloudT::Ptr cloud_line(new PointCloudT);	//直线内点点云
    //    pcl::copyPointCloud<PointT>(*pointsFORpolyline, inliers, *cloud_line);
    //    for (int j = i; j < i + 20; j++)
    //    {
    //        bool flag = false;
    //        for (int k = 0; k < inliers.size(); k++)
    //        {
    //            if (inliers[k] == j)
    //                flag = true;
    //        }
    //        if (flag == true)
    //            left_train_sample[j][1] = coefficient[4] * ((left_train_sample[j][0] - coefficient[0]) / coefficient[3]) + coefficient[1];
    //    }
    //}
    //pcl::PointCloud<pcl::PointXYZ>::Ptr renderPoints(new pcl::PointCloud<pcl::PointXYZ>);
    //pcl::copyPointCloud(*cloud_line, *renderPoints);
    ///*renderWidget_->removeShape("polyline_points");*/
    //renderWidget_->addPoints(renderPoints, "polyline_points1", 255, 255, 0, 15);

    //Eigen::VectorXf coefficient;
    //ransac.getModelCoefficients(coefficient);
    //cout << "   (x - " << coefficient[0] << ") / " << coefficient[3]
    //    << " = (y - " << coefficient[1] << ") / " << coefficient[4]
    //    << " = (z - " << coefficient[2] << ") / " << coefficient[5]
    //    << endl;
 //   /******************************************************************/

    pcl::PointCloud<pcl::PointXYZ>::Ptr left_train_pcd_(new pcl::PointCloud<pcl::PointXYZ>);

    //for (int i = 0; i < cloud_line->points.size(); i++)
    //{
    //    pcl::PointXYZ p;
    //    p.x = cloud_line->points[i].x;
    //    p.y = coefficient[4] * ((p.x - coefficient[0]) / coefficient[3]) + coefficient[1];
    //    p.z = left_train_sample[inliers[i]][2];

    //  /*  p.x = cloud_line->points[i].x;
    //    p.y = left_train_sample[inliers[i]][1];
    //    p.z = left_train_sample[inliers[i]][2];*/
    //    left_train_pcd_->push_back(p);
    //}
    
    for (int i = 0; i < left_train_sample.size(); i++)
    {
        pcl::PointXYZ p;
        p.x = left_train_sample[i][0];
        p.y = left_train_sample[i][1];
        p.z = left_train_sample[i][2];
        left_train_pcd_->push_back(p);
    }

    insertLinePoints(*left_train_pcd_, 0.01);//插值成1cm一个的点

   /* pcl::PointCloud<pcl::PointXYZ>::Ptr left_train_pcd_123(new pcl::PointCloud<pcl::PointXYZ>);
    for (int i = 1; i < left_train_pcd_->points.size(); i++)
    {
        Vector3d normal;
        normal[1] = -(left_train_pcd_->points[i].x - left_train_pcd_->points[i - 1].x);
        normal[0] = (left_train_pcd_->points[i].y - left_train_pcd_->points[i - 1].y);

        pcl::PointXYZ p;
        p.x = left_train_pcd_->points[i].x + 0.75 * normal[0] / sqrt(normal[0] * normal[0] + normal[1] * normal[1]);
        p.y = left_train_pcd_->points[i].y + 0.75 * normal[1] / sqrt(normal[0] * normal[0] + normal[1] * normal[1]);
        p.z = left_train_pcd_->points[i].z;
        left_train_pcd_123->push_back(p);
    }
    pcl::PointCloud<pcl::PointXYZ>::Ptr renderPoints_l(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::copyPointCloud(*left_train_pcd_123, *renderPoints_l);
    renderWidget_->addPoints(renderPoints_l, "polyline_points_l", 0, 255, 255, 2);*/

    left_train_sample.clear();

    for (int i = 0; i < left_train_pcd_->points.size(); i++)
    {
        Vector3d p;
        p[0] = left_train_pcd_->points[i].x;
        p[1] = left_train_pcd_->points[i].y;
        p[2] = left_train_pcd_->points[i].z;
        left_train_sample.push_back(p);
    }
    /*renderWidget_->addPoints(left_train_pcd_, "left_train_points123", 255, 0, 0, 1);*/
    /*string path = "leftTrainSamplePoints.pcd";
    pcl::io::savePCDFileASCII(path, *pointsFORpolyline);
	string path1 = "leftTrainSamplePoints1.pcd";
	pcl::io::savePCDFileASCII(path1, *left_train_pcd_);*/
}

vector<Vector3d> trainStation_::sort_points(vector<Vector3d> points)//生成有序点链
{
    std::cout << "points.size():" << points.size() << endl;
    vector<Vector3d> ordered_points;
    Vector3d start_point;
    vector<int> flags;

    //寻找点链端点
    pcl::PointCloud<PointT>::Ptr clouds_track(new pcl::PointCloud<PointT>);
    clouds_track->width = points.size();
    clouds_track->height = 1;
    clouds_track->resize(points.size());
    for (long j = 0; j < points.size(); j++)
    {
        clouds_track->points[j].x = points[j][0];
        clouds_track->points[j].y = points[j][1];
        clouds_track->points[j].z = 0;
        flags.push_back(0);
    }
    pcl::KdTreeFLANN<PointT> kdtree_3;
    kdtree_3.setInputCloud(clouds_track);
    // 在半径r内搜索近邻
    std::vector<int> pointIdxRadiusSearch_3;
    std::vector<float> pointRadiusSquaredDistance_3;
    double radius_3 = 20.0;
    PointT searchPoint2;

    int index = 0;

    start_point[0] = points[0][0];
    start_point[1] = points[0][1];
    start_point[2] = points[0][2];
    flags[0] = 1;
    ordered_points.push_back(start_point);
    int count = 0, count_2 = 0;
    std::cout << "start_point[0]:" << start_point[0] << "start_point[1]:" << start_point[1] << endl;
    searchPoint2.x = start_point[0];
    searchPoint2.y = start_point[1];
    while (1)
    {
        bool flag_2 = true;
        if (kdtree_3.radiusSearch(searchPoint2, radius_3, pointIdxRadiusSearch_3, pointRadiusSquaredDistance_3) > 0)
        {
            double dx_0 = 0, dy_0 = 0;
            double min = 10000000000;
            for (int i = 0; i < pointRadiusSquaredDistance_3.size(); i++)
            {
                if (pointRadiusSquaredDistance_3[i] < min && flags[pointIdxRadiusSearch_3[i]] == 0)
                {
                    flag_2 = false;
                    min = pointRadiusSquaredDistance_3[i];
                    index = i;
                }
            }
        }
        if (flag_2 == false)
        {
            ordered_points.push_back(points[pointIdxRadiusSearch_3[index]]);
            flags[pointIdxRadiusSearch_3[index]] = 1;
            searchPoint2.x = points[pointIdxRadiusSearch_3[index]][0];
            searchPoint2.y = points[pointIdxRadiusSearch_3[index]][1];
        }

        if (flag_2 == true)
        {
            break;
        }

        count++;
    }
    return ordered_points;
}

void trainStation_::leftTrailPtOptmize()//左轨点优化
{
    pcl::PointCloud<PointT>::Ptr clouds_track(new pcl::PointCloud<PointT>);
    clouds_track->width = right_train_sample.size();
    clouds_track->height = 1;
    clouds_track->resize(right_train_sample.size());
    for (long j = 0; j < right_train_sample.size(); j++)
    {
        clouds_track->points[j].x = right_train_sample[j][0];
        clouds_track->points[j].y = right_train_sample[j][1];
        clouds_track->points[j].z = 0;
    }
    pcl::KdTreeFLANN<PointT>kdtree_3;
    kdtree_3.setInputCloud(clouds_track);
    // 在半径r内搜索近邻
    std::vector<int> pointIdxRadiusSearch_3;
    std::vector<float> pointRadiusSquaredDistance_3;
    double radius_3 = 3.0;
    int id = 1;
    int count = 0;
    vector<vector<Vector3d>> true_stake;
    int flag = 0;
    for (long i = 0; i < left_train_sample.size(); i++)
    {
        Vector3d point;
        vector<Vector3d> left_right;
        PointT searchPoint2;
        searchPoint2.x = left_train_sample[i][0];
        searchPoint2.y = left_train_sample[i][1];
        searchPoint2.z = 0;
        if (kdtree_3.radiusSearch(searchPoint2, radius_3, pointIdxRadiusSearch_3, pointRadiusSquaredDistance_3) > 0)
        {
            int index = 0;
           /* double mindis = 1000000;
            for (int j = 0; j < pointRadiusSquaredDistance_3.size(); j++)
            {
                if (pointRadiusSquaredDistance_3[j] < mindis && pointRadiusSquaredDistance_3[j] < 1.505 && pointRadiusSquaredDistance_3[j] > 1.485)
                {
                    mindis = pointRadiusSquaredDistance_3[j];
                    index = j;
                }
            }*/
            point = right_train_sample[pointIdxRadiusSearch_3[index]];

            Vector3f v, h;
            if (i+100 < left_train_sample.size())
            {
                h[0] = left_train_sample[i + 100][0] - left_train_sample[i][0];
                h[1] = left_train_sample[i + 100][1] - left_train_sample[i][1];
                h[2] = 0;
            }
            else
            {
                h[0] = left_train_sample[i][0] - left_train_sample[i - 100][0];
                h[1] = left_train_sample[i][1] - left_train_sample[i - 100][1];
                h[2] = 0;
            }

            v[0] = right_train_sample[pointIdxRadiusSearch_3[index]][0] - left_train_sample[i][0];
            v[1] = right_train_sample[pointIdxRadiusSearch_3[index]][1] - left_train_sample[i][1];
            v[2] = 0;
            if (v.dot(h) < 0)
                v = -v;
            float ang = pcl::getAngle3D(v, h, true);
            point = right_train_sample[pointIdxRadiusSearch_3[index]];
            double dis1= sqrt((point[0] - left_train_sample[i][0]) * (point[0] - left_train_sample[i][0]) + (point[1] - left_train_sample[i][1]) * (point[1] - left_train_sample[i][1]));
            int flag_flag = 0;
            if (ang >= 80 && dis1 > 1.485 && dis1 < 1.525)
            {
                flag = i;
                left_right.push_back(left_train_sample[i]);
                left_right.push_back(point);
                true_stake.push_back(left_right);
                flag_flag = 1;
            }
            /*if (flag_flag == 0)
                std::cout << "flag_flag:" << flag_flag << "ang:" << ang << "dis1:" << dis1 << "x:" << left_train_sample[i][0] << "y:" << left_train_sample[i][1] << endl;*/
            if (ang < 80)
            {
                break;
            }
   
        }
    }//不一定每个左采样点都能找到配对的右采样点
  
    left_train_sample.clear();
    right_train_sample.clear();
    for (int i = 0; i < true_stake.size(); i++)
    {
        left_train_sample.push_back(true_stake[i][0]);
        right_train_sample.push_back(true_stake[i][1]);
    }


    true_stake.clear();
	/*pcl::PointCloud<pcl::PointXYZ>::Ptr left_train_sample_(new pcl::PointCloud<pcl::PointXYZ>);
	for (int i = 0; i < left_train_sample.size(); i++)
	{
		pcl::PointXYZ p;
		p.x = left_train_sample[i][0];
		p.y = left_train_sample[i][1];
		p.z = left_train_sample[i][2];
		left_train_sample_->emplace_back(p);
	}

	string path = "left_train_sample_.pcd";
	pcl::io::savePCDFileASCII(path, *left_train_sample_);

	pcl::PointCloud<pcl::PointXYZ>::Ptr right_train_sample_(new pcl::PointCloud<pcl::PointXYZ>);
	for (int i = 0; i < right_train_sample.size(); i++)
	{
		pcl::PointXYZ p;
		p.x = right_train_sample[i][0];
		p.y = right_train_sample[i][1];
		p.z = right_train_sample[i][2];
		right_train_sample_->emplace_back(p);
	}

	path = "right_train_sample_.pcd";
	pcl::io::savePCDFileASCII(path, *right_train_sample_);*/


    pcl::PointCloud<pcl::PointXYZ>::Ptr left_train_pcd_(new pcl::PointCloud<pcl::PointXYZ>);
    for (int i = 0; i < left_train_sample.size(); i++)
    {
        pcl::PointXYZ p;
        p.x = left_train_sample[i][0];
        p.y = left_train_sample[i][1];
        p.z = left_train_sample[i][2];
        left_train_pcd_->push_back(p);
    }

    insertLinePoints(*left_train_pcd_, 0.01);//插值成1cm一个的点

    left_train_sample.clear();

    for (int i = 0; i < left_train_pcd_->points.size(); i++)
    {
        Vector3d p;
        p[0] = left_train_pcd_->points[i].x;
        p[1] = left_train_pcd_->points[i].y;
        p[2] = left_train_pcd_->points[i].z;
        left_train_sample.push_back(p);
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr right_train_pcd_(new pcl::PointCloud<pcl::PointXYZ>);
    for (int i = 0; i < right_train_sample.size(); i++)
    {
        pcl::PointXYZ p;
        p.x = right_train_sample[i][0];
        p.y = right_train_sample[i][1];
        p.z = right_train_sample[i][2];
        right_train_pcd_->push_back(p);
    }

    insertLinePoints(*right_train_pcd_, 0.01);//插值成1cm一个的点

    right_train_sample.clear();

    for (int i = 0; i < right_train_pcd_->points.size(); i++)
    {
        Vector3d p;
        p[0] = right_train_pcd_->points[i].x;
        p[1] = right_train_pcd_->points[i].y;
        p[2] = right_train_pcd_->points[i].z;
        right_train_sample.push_back(p);
    }

    left_dense = left_train_sample;
    right_dense = right_train_sample;

    left_train = left_dense;
    pcl::PointCloud<pcl::PointXYZ>::Ptr leftTrain(new pcl::PointCloud<pcl::PointXYZ>);
    for (int i = 0; i < left_train.size(); i++)
    {
        pcl::PointXYZ p;
        p.x = left_train[i][0];
        p.y = left_train[i][1];
        p.z = left_train[i][2];
        leftTrain->emplace_back(p);
    }

    /* path = "leftTrainOptimizePoints.pcd";
    pcl::io::savePCDFileASCII(path, *leftTrain);*/
}

void trainStation_::generatePoints_right()//生成右轨点采样点
{
    right_train_sample.clear();
    pointsFORpolyline->points.clear();
    /*generateSamplePoint();*/
	if (!mycloud.KdTree_mycloud)
	{
		mycloud.KdTree_mycloud.reset(new pcl::search::KdTree<PointT>);
		mycloud.KdTree_mycloud->setInputCloud(mycloud.cloud);
	}

	PointT pt1, pt2;
	pcl::copyPoint(seedPointClouds.points[0], pt1);
	pcl::copyPoint(seedPointClouds.points[1], pt2);

	Eigen::Vector3f ref_direc;
	ref_direc << pt2.x - pt1.x, pt2.y - pt1.y, 0;

	/*getMidPoint(pt1, mycloud, ref_direc);
	getMidPoint(pt2, mycloud, ref_direc);

	pcl::copyPoint(pt1, seedPointClouds.points[0]);
	pcl::copyPoint(pt2, seedPointClouds.points[1]);*/
	/**pointsFORpolyline += seedPointClouds;*/
	float r = 0;
	/*seedPointClouds.points[1] = seedPointClouds.points[0];*/
	for (int i = 1; i < seedPointClouds.points.size(); i++)
	{
		if (i+1 < seedPointClouds.points.size())
		{
			continue;
		}

		PointCloudT::Ptr cloud_(new PointCloudT);
		r = 1;
		bool togo = false;

		vector<int> idx;
		vector<float> sqt;

		PointT seedPoint = seedPointClouds[i];

		mycloud.KdTree_mycloud->radiusSearch(seedPoint, r, idx, sqt);

		if (idx.size() < 5)
			break;
		pcl::copyPointCloud(*mycloud.cloud, idx, *cloud_);

		PointCloudT::Ptr  center_points(new PointCloudT);

		getGrowingDerection_track(seedPointClouds[i], *cloud_, ref_direc, *center_points);

        if (center_points->points.size() > 0)
        {
            int seedPointClouds_points_num = seedPointClouds.points.size();
            for (int j = 0; j < center_points->points.size(); j++)
            {
                PointT ptn;
                ptn.x = center_points->points[j].x, ptn.y = center_points->points[j].y, ptn.z = center_points->points[j].z;
                getMidPoint(ptn, mycloud, ref_direc);
                if (abs(seedPointClouds.points[seedPointClouds_points_num - 1].z - ptn.z) > 0.1)
                    ptn.z = seedPointClouds.points[seedPointClouds_points_num - 1].z;
                seedPointClouds.points.emplace_back(ptn);
            }

            int a = seedPointClouds_points_num - 1;
            int b = seedPointClouds_points_num - 2;
            ref_direc << seedPointClouds.points[a].x - seedPointClouds.points[b].x, seedPointClouds.points[a].y - seedPointClouds.points[b].y, seedPointClouds.points[a].z - seedPointClouds.points[b].z;
        }
	}

	*pointsFORpolyline += seedPointClouds;

    /*pcl::PointCloud<pcl::PointXYZ>::Ptr renderPoints1(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::copyPointCloud(*pointsFORpolyline, *renderPoints1);
    renderWidget_->addPoints(renderPoints1, "polyline_points2", 255, 0, 0, 16);*/


    for (int i = 0; i < pointsFORpolyline->points.size(); i++)
    {
        Vector3d p;
        p[0] = pointsFORpolyline->points[i].x;
        p[1] = pointsFORpolyline->points[i].y;
        p[2] = pointsFORpolyline->points[i].z;
        right_train_sample.push_back(p);
    }

	Vector3f v_1;
	Vector3f v_2;
    Vector3f v_3;
    Vector3f v_4;
    vector<double> angles;
    vector<double> z_diff;
    /*************************检查生成点的平滑性***********************/
    for (int i = 1; i + 1 < right_train_sample.size(); i++)
    {
        double z1 = right_train_sample[i][2] - right_train_sample[i - 1][2];
        double z2 = right_train_sample[i + 1][2] - right_train_sample[i][2];
        double z_d = (z1 * z2);
        z_diff.push_back(z_d);
    }

    for (int i = 1; i + 1 < right_train_sample.size(); i++)
    {
        if (z_diff[i - 1] < 0)
        {
           /* right_train_sample[i][0] = (right_train_sample[i - 1][0] + right_train_sample[i + 1][0]) / 2;
            right_train_sample[i][1] = (right_train_sample[i - 1][1] + right_train_sample[i + 1][1]) / 2;*/
            right_train_sample[i][2] = (right_train_sample[i - 1][2] + right_train_sample[i + 1][2]) / 2;
        }
    }

    pointsFORpolyline->clear();
    for (int i = 0; i < right_train_sample.size(); i++)
    {
        PointT p;
        p.x = right_train_sample[i][0];
        p.y = right_train_sample[i][1];
        p.z = right_train_sample[i][2];
        pointsFORpolyline->push_back(p);
    }
    //pcl::PointCloud<pcl::PointXYZ>::Ptr renderPoints5(new pcl::PointCloud<pcl::PointXYZ>);
    //pcl::copyPointCloud(*pointsFORpolyline, *renderPoints5);
    ///*renderWidget_->removeShape("polyline_points");*/
    //renderWidget_->addPoints(renderPoints5, "polyline_points5", 0, 255, 0, 10);

	pcl::PointCloud<pcl::PointXYZ>::Ptr right_train_pcd_(new pcl::PointCloud<pcl::PointXYZ>);
	for (int i = 0; i < right_train_sample.size(); i++)
	{
		pcl::PointXYZ p;
		p.x = right_train_sample[i][0];
		p.y = right_train_sample[i][1];
		p.z = right_train_sample[i][2];
        right_train_pcd_->push_back(p);
	}

    insertLinePoints(*right_train_pcd_, 0.01);

    right_train_sample.clear();

    for (int i = 0; i < right_train_pcd_->points.size(); i++)
    {
        Vector3d p;
        p[0] = right_train_pcd_->points[i].x;
        p[1] = right_train_pcd_->points[i].y;
        p[2] = right_train_pcd_->points[i].z;
        right_train_sample.push_back(p);
    }

	/*renderWidget_->addPoints(right_train_pcd_, "right_train_points1234", 255, 0, 0, 1);*/
	/*string path = "rightTrainSamplePoints.pcd";
	pcl::io::savePCDFileASCII(path, *pointsFORpolyline);*/
}

void trainStation_::rightTrailPtOptmize()//右轨点优化
{
        right_train = right_dense;
}

void trainStation_::generateSamplePointLine_elect()
{
    if (!mycloud.KdTree_mycloud)
    {
        mycloud.KdTree_mycloud.reset(new pcl::search::KdTree<PointT>);
        mycloud.KdTree_mycloud->setInputCloud(mycloud.cloud);
    }
    Eigen::Vector3f ref_direc;
    
    PointT pt1, pt2;
    pcl::copyPoint(seedPointClouds.points[0], pt1);
    pcl::copyPoint(seedPointClouds.points[1], pt2);
    ref_direc << pt2.x - pt1.x, pt2.y - pt1.y, pt2.z - pt1.z;
    getMidPoint(pt1, mycloud, ref_direc);
    getMidPoint(pt2, mycloud, ref_direc);
    pcl::copyPoint(pt1,seedPointClouds.points[0]);
    pcl::copyPoint(pt2,seedPointClouds.points[1]);
    ref_direc << pt2.x - pt1.x, pt2.y - pt1.y, pt2.z - pt1.z;
   

    for (int i = 1; i < seedPointClouds.points.size(); i++)
    {
        //pcl::io::savePCDFileBinaryCompressed("C:\\Users\\asus\\Desktop\\seedPoints.pcd", seedPointClouds);
        if (i < seedPointClouds.points.size() - 1)
        {
            continue;
        }
        PointCloudT::Ptr cloud_(new PointCloudT);
        vector<int> idx;
        vector<float> sqt;
        mycloud.KdTree_mycloud->radiusSearch(seedPointClouds.points[i], 0.5, idx, sqt);
        if (idx.size() < 2) break;
        pcl::copyPointCloud(*mycloud.cloud, idx, *cloud_);

        PointCloudT::Ptr  center_points(new PointCloudT);
        getGrowingDerection_elect(seedPointClouds[i], *cloud_, ref_direc, *center_points);

        if (center_points->points.size() == 0)
        {
            mycloud.KdTree_mycloud->radiusSearch(seedPointClouds.points[i], 2, idx, sqt);
            pcl::copyPointCloud(*mycloud.cloud, idx, *cloud_);
            getGrowingDerection_elect_ex(seedPointClouds[i], *cloud_, ref_direc, *center_points);
        }






        vector<int> inner_id;
        XG::modularFunction mfn;
        for (int ik = 0; ik < center_points->points.size(); ik++)
        {

            Eigen::Vector3f v = center_points->points[ik].getVector3fMap() - seedPointClouds.points[i].getVector3fMap();

            float ang = pcl::getAngle3D(ref_direc, v, true);

            //std::cerr <<" ang = "<<   ang << std::endl;
            if (ang < 5)
            {
                vector<int> idx1, idx2;
                vector<float> sqt;
                mycloud.KdTree_mycloud->radiusSearch(center_points->points[ik], 0.02, idx1, sqt);
                mycloud.KdTree_mycloud->radiusSearch(center_points->points[ik], 0.05, idx2, sqt);

                if (1/*(idx2.size() - idx1.size()) < 5*/)
                {
                    PointCloudT ctp;
                    pcl::copyPointCloud(*mycloud.cloud, idx2, ctp);
                    float d = mfn.getMaxDiff(ctp, "z");
                    //std::cerr << "d = "<< d << std::endl;
                    if (d < 0.1)
                    {
                        inner_id.emplace_back(ik);
                    }                   
                }
            }
           
        }


        PointCloudT::Ptr cloud_inner(new PointCloudT);
        pcl::copyPointCloud(*center_points, inner_id, *cloud_inner);
        pcl::copyPointCloud(*cloud_inner, *center_points);

        if (center_points->points.size() > 0)
        {
            for (int j = 0; j < center_points->points.size(); j++)
            {
                PointT ptn;
                ptn.x = center_points->points[j].x, ptn.y = center_points->points[j].y, ptn.z = center_points->points[j].z;
                getMidPoint(ptn, mycloud, ref_direc);

                if (abs(ptn.z - seedPointClouds.points[seedPointClouds.points.size() - 1].z) > 0.03)//若新增长点与种子点高差差0.03
                {
                    if (ptn.z > seedPointClouds.points[seedPointClouds.points.size() - 1].z)//如果新增长点比种子点高
                    {
                        ptn.z = seedPointClouds.points[seedPointClouds.points.size() - 1].z + 0.01;
                    }
                    else //如果新增长点比种子点低
                    {
                        ptn.z = seedPointClouds.points[seedPointClouds.points.size() - 1].z - 0.01;
                    }
                }
                seedPointClouds.points.emplace_back(ptn);
            }

            //pcl::io::savePCDFileBinaryCompressed("C:\\Users\\asus\\Desktop\\s.pcd", seedPointClouds);
            int a = seedPointClouds.points.size() - 1;
            int b = seedPointClouds.points.size() - 2;
            ref_direc = seedPointClouds.points[a].getVector3fMap() - seedPointClouds.points[b].getVector3fMap();
        }
    }

    *pointsFORpolyline += seedPointClouds;

    pcl::PointCloud<pcl::PointXYZ>::Ptr renderPoints(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::copyPointCloud(*pointsFORpolyline, *renderPoints);
    renderWidget_->removeShape("polyline_points");
    renderWidget_->addPoints(renderPoints, "polyline_points", 176, 255, 0, 6);

    //std::string filename_track_line = "E:\\Rail_BIM_Model_Construction\\result\\center.pcd";
    //pcl::io::savePCDFileASCII(filename_track_line, *pointsFORpolyline);
}

void trainStation_::getMidPoint(PointT & pt, MyCloud & mycloud, Eigen::Vector3f & ref_direct)
{
    Eigen::Vector2f normal;
    normal << ref_direct(0), ref_direct(1);
    
    vector<int> idx;
    vector<float> sqt;

    mycloud.KdTree_mycloud->radiusSearch(pt, 0.20, idx, sqt);

    PointCloudT cloud;
    float maxZ = 0;
    XG::modularFunction mfn;
    if (idx.size() > 0)
    {
        pcl::copyPointCloud(*mycloud.cloud, idx, cloud);
        float diffZ = mfn.getMaxDiff(*mycloud.cloud, idx, "z", maxZ);
    }
    
    vector<float> R_z;
    for (int i = 0; i < idx.size(); i++)
    {
        R_z.push_back(cloud.points[i].z);
    }

    sort(R_z.begin(), R_z.end());

    PointCloudT ct;
    PointCloudT ctt;
    vector<float> r_z;
    double z_mean = 0;
    double z_stdDev = 0;
    int startId = 0;
    int near_num = idx.size();
    if (near_num > 2)
    {
        startId = near_num - 2;
        for (int j = startId; j > 0; j--)
        {
            for (int i = 0; i < near_num; i++)
            {
                if ((maxZ >= cloud.points[i].z) && (maxZ - cloud.points[i].z) < 0.03)//找到邻域内高程与最高点相差3cm以内的点
                {
                    /* Eigen::Vector3f coeff;
                     mfn.get2dLine(coeff, normal, pt);
                     float d = mfn.getDistanceFromPoint2Line_2d(cloud.points[i].x, cloud.points[i].y, coeff);*/

                     //std::cerr << d << std::endl;
                     /*if (d < 0.05)
                     {*/
                    ct.points.emplace_back(cloud.points[i]);
                    r_z.push_back(cloud.points[i].z);
                    /* }*/
                }
                if ((maxZ >= cloud.points[i].z) && (maxZ - cloud.points[i].z) < 0.05)//找到邻域内高程与最高点相差3cm以内的点
                {
                    ctt.points.emplace_back(cloud.points[i]);
                }
            }

            sort(r_z.begin(), r_z.end());

            /*double sum = 0;
            double SUM = 0;
            for (int i = 0; i < r_z.size(); i++)
            {
                sum += r_z[i];
                SUM += r_z[i] * r_z[i];
                std::cout << r_z[i] << endl;
            }
            double z_stdDev_1 = sqrt((SUM - sum * sum / (double(r_z.size()))) / (r_z.size() - 1));
            std::cout << "sum * sum / (double(r_z.size())):" << setiosflags(ios::fixed) << setprecision(12) <<sum * sum / (double(r_z.size())) << endl;
            std::cout << "sum:" << setiosflags(ios::fixed) << setprecision(12) << sum << endl;
            std::cout << "SUM:" << setiosflags(ios::fixed) << setprecision(12) << SUM << endl;
            std::cout << "(SUM - sum * sum / (double(r_z.size())):" << (SUM - sum * sum / (double(r_z.size()))) << endl;
            std::cout << "z_stdDev_1:" << z_stdDev_1 << endl;*/
            if (r_z.size() > 1)
            {
               /* pcl::getMeanStdDev(r_z, z_mean, z_stdDev);*/
                
                double sum = 0;
                double SUM = 0;
                for (int i = 0; i < r_z.size(); i++)
                {
                    sum += r_z[i];
                }
                z_mean = sum / (double(r_z.size()));
                for (int i = 0; i < r_z.size(); i++)
                {
                    SUM += (r_z[i] - z_mean) * (r_z[i] - z_mean);
                }
                z_stdDev = sqrt(SUM/(r_z.size()-1));
            }
            else
            {
                z_mean = r_z[0];
                z_stdDev = 0;
            }

            if (maxZ > z_mean + 1.5 * z_stdDev)
            {
                maxZ = R_z[j];
                r_z.clear();
                ct.clear();
                ctt.clear();
            }
            else
            {
                break;
            }
        }
    }
    else
    {
        for (int i = 0; i < idx.size(); i++)
        {
            if ((maxZ >= cloud.points[i].z) && (maxZ - cloud.points[i].z) < 0.03)//找到邻域内高程与最高点相差3cm以内的点
            {
                /* Eigen::Vector3f coeff;
                 mfn.get2dLine(coeff, normal, pt);
                 float d = mfn.getDistanceFromPoint2Line_2d(cloud.points[i].x, cloud.points[i].y, coeff);*/

                 //std::cerr << d << std::endl;
                 /*if (d < 0.05)
                 {*/
                ct.points.emplace_back(cloud.points[i]);
                /* }*/
            }
            if ((maxZ >= cloud.points[i].z) && (maxZ - cloud.points[i].z) < 0.05)//找到邻域内高程与最高点相差3cm以内的点
            {
                ctt.points.emplace_back(cloud.points[i]);
            }
        }
    }
    //PointT pmin, pmax;
    //pcl::getMaxSegment(ct, pmin, pmax);
    //float dist = pcl::euclideanDistance(pmin, pmax);
    ////std::cerr << dist << std::endl;
    //if (dist > 0.08)
    //{
    //    //Eigen::Vector3f v1, v2, cter;
    //    //v1 << pmin.x, pmin.y, pmin.z;
    //    //v2 << pmax.x, pmax.y, pmax.z;
    //    //cter << pt.x, pt.y, pt.z;
    //    //pcl::io::savePCDFileBinaryCompressed("C:\\Users\\asus\\Desktop\\cloudLp.pcd", ct);
    //     ct.points.resize(0);
    //}

    vector<double> Dis;
    if (ctt.points.size() > 0)
    {
        pcl::PointCloud<pcl::PointXYZ>  trans_cloud;
        double k = -1 * (ref_direct(0) / ref_direct(1));
        double b = ref_direct(1) - k * ref_direct(0);
        double k1 = -1 / k;

        for (int j = 0; j < ctt.points.size(); j++)
        {
            pcl::PointXYZ pt;
            pt.x = ctt.points[j].x;
            pt.y = ctt.points[j].y;
            pt.z = ctt.points[j].z;
            double b1 = pt.y - k1 * pt.x;
            float x = (b1 - b) / (k - k1);
            float y = k1 * x + b1;
            pt.x = x; pt.y = y;
            trans_cloud.push_back(pt);
        }

        Eigen::Vector4f center_;
        double sum_x = 0;
        double sum_y = 0;
        for (int i = 0; i < trans_cloud.points.size(); i++)
        {
            sum_x += trans_cloud.points[i].x;
            sum_y += trans_cloud.points[i].y;
        }
        center_(0) = sum_x / trans_cloud.points.size();
        center_(1) = sum_y / trans_cloud.points.size();

        for (int i = 0; i < trans_cloud.points.size(); i++)
        {
            double dis = sqrt((center_(0) - trans_cloud.points[i].x) * (center_(0) - trans_cloud.points[i].x) +
                (center_(1) - trans_cloud.points[i].y) * (center_(1) - trans_cloud.points[i].y));
            Dis.push_back(dis);
        }

        double sum1 = 0;
        double SUM1 = 0;

        for (int i = 0; i < Dis.size(); i++)
        {
            sum1 += Dis[i];
        }
        double dis_mean = sum1 / (double(Dis.size()));
        for (int i = 0; i < Dis.size(); i++)
        {
            SUM1 += (Dis[i] - dis_mean) * (Dis[i] - dis_mean);
        }
        double dis_stdDev = sqrt(SUM1 / (Dis.size() - 1));
        double t = 0;
        std::cout << dis_mean << " " << dis_stdDev << endl;
        t = dis_mean + 1.5 * dis_stdDev;
        PointCloudT ct_true;
        if (dis_mean < 0.030 || dis_mean > 0.05)
        {
            for (int i = 0; i < ctt.size(); i++)
            {
                if (Dis[i] < t)
                    ct_true.points.emplace_back(ctt.points[i]);
            }
        }
        else
        {

            PointCloudT left;
            PointCloudT right;
            Vector3d normal;
            for (int i = 0; i < ctt.size(); i++)
            {
                normal[0] = center_(0) - trans_cloud.points[i].x;
                normal[1] = center_(1) - trans_cloud.points[i].y;
                double dis = sqrt(normal[0] * normal[0] + normal[1] * normal[1]);
                if (((normal[0] * ref_direct(1) - normal[1] * ref_direct(0)) > 0)/*&&dis<0.04*/)
                    left.points.emplace_back(ctt.points[i]);
                if (((normal[0] * ref_direct(1) - normal[1] * ref_direct(0)) <= 0) /*&& dis < 0.04*/)
                    right.points.emplace_back(ctt.points[i]);
            }
            if (left.points.size() > right.points.size())
                ct_true = left;
            else
                ct_true = right;
            std::cout << left.size() << "  " << right.size() << endl;

        }
        Eigen::Vector4f center_true;
        pcl::compute3DCentroid(ctt, center_true);
        pt.x = center_true(0), pt.y = center_true(1), pt.z = maxZ - 1.5 * z_stdDev;
        // ctt.points.emplace_back(pt);
    }
}

void trainStation_::getMidPoint_withLine(PointT& pt, MyCloud& mycloud, Eigen::Vector3f& ref_direct)
{
    vector<int> idx;
    vector<float> sqt;
    mycloud.KdTree_mycloud->radiusSearch(pt, 0.1, idx, sqt);
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    for (int i = 0; i < idx.size(); i++)
    {
        pcl::PointXYZ pt;
        pt.x = mycloud.cloud->points[idx[i]].x, pt.y = mycloud.cloud->points[idx[i]].y, pt.z = mycloud.cloud->points[idx[i]].z;
        cloud->points.emplace_back(pt);
    }   
    

    pcl::SampleConsensusModelLine<pcl::PointXYZ>::Ptr model_line(new pcl::SampleConsensusModelLine<pcl::PointXYZ>(cloud));
    pcl::RandomSampleConsensus<pcl::PointXYZ> ransac(model_line);
    ransac.setDistanceThreshold(0.04);	//内点到模型的最大距离
    ransac.setMaxIterations(1000);		//最大迭代次数
    ransac.computeModel();				//直线拟合


    Eigen::VectorXf coeff;
    ransac.getModelCoefficients(coeff);

   // coef[0]、coef[1]、coef[2]表示直线上一点的x, y, z 坐标。
   //   coef[3]、coef[4]、coef[5]表示直线的方向向量。

    Eigen::Vector3f coeff_v;
    coeff_v << coeff(3), coeff(4), coeff(5);

    if (ref_direct.dot(coeff_v) < 0)
    {
        coeff_v = -1 * coeff_v;
    }

    float ang = pcl::getAngle3D(ref_direct, coeff_v, true);

    if (ang < 1)
    {
        pt.x = coeff(3), pt.y = coeff(4), pt.z = coeff(5);
    }
    else
    {
        Eigen::Vector4f center_;
        pcl::compute3DCentroid(*mycloud.cloud, idx, center_);
        pt.x = center_(0), pt.y = center_(1), pt.z = center_(2);
    }
    
}


void trainStation_::getGrowingDerection_track(PointT& pt, PointCloudT& cloud_raw, Eigen::Vector3f& ref_dirc, PointCloudT& center_points)
{
    //vector<int> itd;
    //for (int i = 0; i < cloud_raw.points.size(); i++)
    //{
    //    Eigen::Vector3f v;
    //    v << cloud_raw.points[i].x - pt.x, cloud_raw.points[i].y - pt.y, 0;
    //    if (ref_dirc.dot(v) > 0)
    //    {
    //        float ang = pcl::getAngle3D(v, ref_dirc, true);
    //      
    //        if (ang < 1)
    //        {
    //            itd.emplace_back(i);
    //        }
    //    }
    //}
    //PointCloudT cloud;
    //pcl::copyPointCloud(cloud_raw, itd, cloud);

    //if (itd.size() > 0)
    //{
    //    double disMax = 0;
    //    size_t flag = 0;
    //    for (int i = 0; i < itd.size(); i++)
    //    {
    //        double dis = sqrt((cloud.at(i).x - pt.x) * (cloud.at(i).x - pt.x) + (cloud.at(i).y - pt.y) * (cloud.at(i).y - pt.y));
    //        if (dis > disMax)
    //        {
    //            disMax = dis;
    //            flag = i;
    //        }
    //    }

    //    PointT p;
    // 
    //    p = cloud.at(flag);
    //   
    //    getMidPoint(p,mycloud, ref_dirc);
    //    center_points.points.emplace_back(p);
    //    
    //    /*vector<vector<int>> cluster_idx;
    //    XG::modularFunction mf;
    //    mf.EulerDistanceCluster(cloud, 0.05, cluster_idx);

    //    std::cout << "cluster_idx.size():" << cluster_idx.size() << endl;

    //    Eigen::Vector4f centroid;
    //    float min_ang = FLT_MAX;
    //    int min_id;
    //    PointT min_pt;
    //    for (int i = 0; i < cluster_idx.size(); i++)
    //    {
    //        Eigen::Vector4f centroid;
    //        pcl::compute3DCentroid(cloud, cluster_idx[i], centroid);
    //        PointT ptc;
    //        ptc.x = centroid(0), ptc.y = centroid(1), ptc.z = centroid(2);

    //        Eigen::Vector3f v;
    //        v << ptc.x - pt.x, ptc.y - pt.y, ptc.z - pt.z;
    //        float ang = pcl::getAngle3D(v, ref_dirc, true);

    //        if (ang < min_ang)
    //        {
    //            min_ang = ang;
    //            min_id = i;
    //            pcl::copyPoint(ptc, min_pt);
    //        }
    //        
    //    }

    //    if (min_ang < 10)
    //    {
    //        center_points.points.emplace_back(min_pt);
    //        pcl::copyPointCloud(cloud, cluster_idx[min_id], cloud_raw);
    //    }
    //    else
    //    {
    //        center_points.points.resize(0);
    //    }*/
    //}
    //else
    //{
    //    center_points.points.resize(0);
    //}

    PointT p;
    p.x = pt.x + 2 * ref_dirc[0] / sqrt(ref_dirc[0] * ref_dirc[0] + ref_dirc[1] * ref_dirc[1]);
    p.y = pt.y + 2 * ref_dirc[1] / sqrt(ref_dirc[0] * ref_dirc[0] + ref_dirc[1] * ref_dirc[1]);
    p.z = pt.z;
    getMidPoint(p, mycloud, ref_dirc);
    center_points.points.emplace_back(p);
}

void trainStation_::getGrowingDerection_elect_ex(PointT& pt, PointCloudT& cloud_raw, Eigen::Vector3f& ref_dirc, PointCloudT& center_points)
{
    vector<int> itd;
    XG::modularFunction mfn;
    Eigen::Vector3d pt_eig;
    pt_eig << static_cast<double>(pt.x), static_cast<double>(pt.y), static_cast<double>(pt.z);
    vector<Eigen::Vector3d> V_project_pt;

    for (int i = 0; i < cloud_raw.points.size(); i++)
    {
        Eigen::Vector3f v;
        v << cloud_raw.points[i].x - pt.x, cloud_raw.points[i].y - pt.y, cloud_raw.points[i].z - pt.z;
        float dis;
        dis = pcl::euclideanDistance(cloud_raw.points[i], pt);
        if (ref_dirc.dot(v) > 0 && dis > 0.5)
        {
            Eigen::Vector3d ref, p, s_pt, pj_pt;
            ref << static_cast<double>(ref_dirc(0)), static_cast<double>(ref_dirc(1)), static_cast<double>(ref_dirc(2));
            s_pt << static_cast<double>(cloud_raw.points[i].x), static_cast<double>(cloud_raw.points[i].y), static_cast<double>(cloud_raw.points[i].z);
            
            double height = mfn.point2line_distance_3d(ref, pt_eig, s_pt, pj_pt);
           
            float ang = pcl::getAngle3D(v, ref_dirc, true);
            if (ang < 5 && height < 0.04)
            {
                V_project_pt.emplace_back(pj_pt);
                itd.emplace_back(i);
            }

        }
    }


    double dmax = -FLT_MAX;
   
    int i_max/*, i_min*/;
    if (V_project_pt.size() > 3)
    {
        for (int j = 0; j < V_project_pt.size() - 1; j++)
        {
            for (int p = j + 1; p < V_project_pt.size(); p++)
            {
                double d = (V_project_pt[p] - V_project_pt[j]).norm();

                if (d > dmax)
                {
                    dmax = d;
                    i_max = j;
                }
            }
        }
    
        if (dmax > 0.2)
        {
            PointT pp;
            pp.x = V_project_pt[i_max](0);
            pp.y = V_project_pt[i_max](1);
            pp.z = V_project_pt[i_max](2);
            center_points.points.emplace_back(pp);
        }
    }

}




void trainStation_::getGrowingDerection_elect(PointT& pt, PointCloudT& cloud_raw, Eigen::Vector3f& ref_dirc, PointCloudT& center_points)
{
    vector<int> itd;
   // pcl::io::savePCDFileBinaryCompressed("C:\\Users\\asus\\Desktop\\cloud_raw.pcd", cloud_raw);

    for (int i = 0; i < cloud_raw.points.size(); i++)
    {
        Eigen::Vector3f v;
        v << cloud_raw.points[i].x - pt.x, cloud_raw.points[i].y - pt.y, cloud_raw.points[i].z - pt.z;
        if (ref_dirc.dot(v) > 0)
        {
            float ang = pcl::getAngle3D(v, ref_dirc, true);
            if (ang < 5)
            {
                itd.emplace_back(i);
            }

        }
    }
    PointCloudT cloud;
    pcl::copyPointCloud(cloud_raw, itd, cloud);
   // pcl::io::savePCDFileBinaryCompressed("C:\\Users\\asus\\Desktop\\cloudS.pcd", cloud);

   



    if (itd.size() > 0)
    {
        vector<vector<int>> cluster_idx;
        XG::modularFunction mf;
        mf.EulerDistanceCluster(cloud, 0.1, cluster_idx);

        Eigen::Vector4f centroid;
        float min_ang = FLT_MAX;
        int min_id;
        PointT min_pt;
        for (int i = 0; i < cluster_idx.size(); i++)
        {
            Eigen::Vector4f centroid;
            pcl::compute3DCentroid(cloud, cluster_idx[i], centroid);
            PointT ptc;
            ptc.x = centroid(0), ptc.y = centroid(1), ptc.z = centroid(2);

            Eigen::Vector3f v;
            v << ptc.x - pt.x, ptc.y - pt.y, ptc.z - pt.z;
            float ang = pcl::getAngle3D(v, ref_dirc, true);
            //std::cerr << ang << std::endl;
            if (ang < min_ang)
            {
                min_ang = ang;
                min_id = i;
                pcl::copyPoint(ptc, min_pt);
            }

        }

        if (min_ang < 5)
        {
            center_points.points.emplace_back(min_pt);
            pcl::copyPointCloud(cloud, cluster_idx[min_id], cloud_raw);

           // pcl::io::savePCDFileBinaryCompressed("C:\\Users\\asus\\Desktop\\cloudC.pcd", center_points);
        }
        else
        {
            center_points.points.resize(0);
        }



    }
}

void trainStation_::addSamplePoint()
{
	this->disconnect(viewerEvent_callback);
    pointsFORpolyline->clear();
	//deleteOffsetPointsDone();

	renderWidget_->toolManager->changeTool(PickPointTool);
	viewerEvent_callback = connect(renderWidget_->toolPick.get(), &ToolPick::pickPointCallback, this, &trainStation_::callBack_addSamplePoint, Qt::UniqueConnection);

	//selectSeed();
	//pointsFORpolyline.points.emplace_back(seedPoint);

	inOrder = false;
}

void trainStation_::generateSamplePointDone()
{
	this->disconnect(viewerEvent_callback);

	if (renderWidget_->toolManager->getToolType() != CameraTool)
	{
		renderWidget_->toolManager->changeTool(CameraTool);
	}

	/*renderWidget_->removeShape("clicked_points");
	renderWidget_->removeShape("polyline_points");*/

    for (int i = 1; i < pointsFORpolyline->size(); i++)
    {
        Vector3d p;
        vector<Vector3d> l_r_c;
        p[0] = pointsFORpolyline->points[i - 1].x;
        p[1] = pointsFORpolyline->points[i - 1].y;
        p[2] = pointsFORpolyline->points[i - 1].z;
        l_r_c.push_back(p);
        p[0] = pointsFORpolyline->points[i].x;
        p[1] = pointsFORpolyline->points[i].y;
        p[2] = pointsFORpolyline->points[i].z;
        l_r_c.push_back(p);
        p[0] = (pointsFORpolyline->points[i - 1].x + pointsFORpolyline->points[i].x) / 2;
        p[1] = (pointsFORpolyline->points[i - 1].y + pointsFORpolyline->points[i].y) / 2;
        if (pointsFORpolyline->points[i - 1].z > pointsFORpolyline->points[i].z)
            p[2] = pointsFORpolyline->points[i].z;
        else
            p[2] = pointsFORpolyline->points[i - 1].z;
        l_r_c.push_back(p);
        trainCenterPt.push_back(l_r_c);
        i++;
    }
	/*pcl::PointCloud<pcl::PointXYZ>::Ptr renderPoints(new pcl::PointCloud<pcl::PointXYZ>);
	pcl::copyPointCloud(*pointsFORpolyline, *renderPoints);
	renderWidget_->addPoints(renderPoints, "polyline_points", 176, 255, 0, 6);*/
}

void trainStation_::selectOffsetPoints_polygonMode()
{
	this->disconnect(viewerEvent_callback);

	renderWidget_->toolManager->changeTool(DrawPolygonTool);
	viewerEvent_callback = connect(renderWidget_->toolDrawPolygon.get(), &ToolDrawPolygon::drawPolygonCallback, this, &trainStation_::callBack_deletePolygonSelect, Qt::UniqueConnection);

	selectedPolygon.clear();
}

void trainStation_::selectSwitch_polygonMode()
{
    for (int i = 0; i < differentRailCenterPoints.size(); i++)
    {
        MyCloudPtr newPcd;
        newPcd.reset(new MyCloud);
        for (int j = 0; j < differentRailCenterPoints[i].size(); j++)
        {
            PointT P;
            P.x = differentRailCenterPoints[i][j].points[0];
            P.y = differentRailCenterPoints[i][j].points[1];
            P.z = differentRailCenterPoints[i][j].points[2];
            newPcd->cloud->points.push_back(P);
        }
        newPcd->toPointCloudGL();
        newPcd->setName("rail" + QString::number(i));
        QColor color_;
        color_ = Qt::yellow;
        Eigen::Vector4i singleColor(color_.red(), color_.green(), color_.blue(), 255);
        newPcd->setSingleColor(singleColor);
        newPcd->setAttributeMode(RENDER_COLOR_MODE::COLOR_FROM_SINGLE);
        renderWidget_->removePointCloud("rail" + QString::number(i));
        renderWidget_->addPointCloud(newPcd, false);
    }

    emit needPassComboBox_5and6_index();

    int index_1 = comboBox_5_currentIndex;
    if (index_1 == -1)
    {
        QMessageBox::information(NULL, "", "请选择轨道中线");
        return;
    }

    int index_2 = comboBox_6_currentIndex;
    if (index_2 == -1)
    {
        QMessageBox::information(NULL, "", "请选择轨道中线");
        return;
    }

    vector<int> flag_rail_id;
    flag_rail_id.push_back(index_1);
    flag_rail_id.push_back(index_2);

    for (int i = 0; i < flag_rail_id.size(); i++)
    {
        MyCloudPtr newPcd;
        newPcd.reset(new MyCloud);

        for (int j = 0; j < differentRailCenterPoints[flag_rail_id[i]].size(); j++)
        {
            PointT pt;
            pt.x = differentRailCenterPoints[flag_rail_id[i]][j].points[0];
            pt.y = differentRailCenterPoints[flag_rail_id[i]][j].points[1];
            pt.z = differentRailCenterPoints[flag_rail_id[i]][j].points[2];
            newPcd->cloud->points.push_back(pt);
        }

        newPcd->toPointCloudGL();
        newPcd->setName("rail" + QString::number(flag_rail_id[i]));
        QColor color_;
        if (flag_rail_id[i] == ui->comboBox_5->currentIndex())
        {
            color_ = Qt::red;
        }
        else
        {
            color_ = Qt::blue;
        }
        Eigen::Vector4i singleColor(color_.red(), color_.green(), color_.blue(), 255);
        newPcd->setSingleColor(singleColor);
        newPcd->setAttributeMode(RENDER_COLOR_MODE::COLOR_FROM_SINGLE);

        renderWidget_->removePointCloud("rail" + QString::number(flag_rail_id[i]));
        renderWidget_->addPointCloud(newPcd, false);
    }

    this->disconnect(viewerEvent_callback);
    renderWidget_->toolManager->changeTool(DrawPolygonTool);
    viewerEvent_callback = connect(renderWidget_->toolDrawPolygon.get(), &ToolDrawPolygon::drawPolygonCallback, this, &trainStation_::callBack_switchPolygonSelect, Qt::UniqueConnection);

    selectedPolygon.clear();
}

void trainStation_::deleteOffsetPointsDone()
{
    this->disconnect(viewerEvent_callback);

    if (offsetPoints.size() == 0)
    {
        return;
    }

	PointCloudT outputCloud;
	pcl::ExtractIndices<PointT> extract;
	extract.setInputCloud(pointsFORpolyline);
	extract.setIndices(pcl::make_shared<std::vector<int>>(offsetPoints));
	extract.setNegative(true);
	extract.filter(outputCloud);

	pcl::copyPointCloud(outputCloud, *pointsFORpolyline);
	renderWidget_->removeShape("polyline_points");

	pcl::PointCloud<pcl::PointXYZ>::Ptr renderPoints(new pcl::PointCloud<pcl::PointXYZ>);
	pcl::copyPointCloud(*pointsFORpolyline, *renderPoints);
	renderWidget_->addPoints(renderPoints, "polyline_points", 176, 255, 0, 6);

    insertOnce = false;
}

void trainStation_::polygonMode_delete()
{
    pointsFORpolyline->clear();
    for (int i = 0; i < trainCenterPt_sample.size(); i++)
    {
            PointT pt;
            pt.x = trainCenterPt_sample[i][0][0];
            pt.y = trainCenterPt_sample[i][0][1];
            pt.z = trainCenterPt_sample[i][0][2];
            pointsFORpolyline->push_back(pt);
    }
   
	PointCloudT::Ptr cloudIn_Prj(new PointCloudT);
	cloudIn_Prj->resize(pointsFORpolyline->points.size());

	//将点云和多边形投影到屏幕空间
#pragma omp parallel for
	for (int i = 0; i < pointsFORpolyline->points.size(); i++)
	{
		PointT pt = pointsFORpolyline->points[i];
		Vector2f window_cord = renderWidget_->camera->convert_3dTo2d(Eigen::Vector3f(pt.x, pt.y, pt.z));
		//Eigen::Vector4d window_cord;
		//camera1.cvtWindowCoordinates(pt, window_cord, proj * view);

		PointT pt_trans;
		pt_trans.x = window_cord.x();
		pt_trans.y = window_cord.y();

		cloudIn_Prj->points[i] = pt_trans;
	}

    //检测点是否在多边形内部（https://www.cnblogs.com/z-web-2017/p/10923985.html）
	double* PloyXarr = new double[selectedPolygon.size()];
	double* PloyYarr = new double[selectedPolygon.size()];
	for (int i = 0; i < selectedPolygon.size(); i++)
	{
		PloyXarr[i] = selectedPolygon[i].x;
		PloyYarr[i] = selectedPolygon[i].y;
	}

	std::vector<int> checkEveryPoint;
	checkEveryPoint.resize(cloudIn_Prj->points.size());

#pragma omp parallel for
	for (int i = 0; i < cloudIn_Prj->points.size(); i++)
	{
		checkEveryPoint[i] = MyTool::inOrNot1n(selectedPolygon.size(), PloyXarr, PloyYarr, cloudIn_Prj->points[i].x, cloudIn_Prj->points[i].y);
	}

	//vector<int> offsetIndices;
	for (int i = 0; i < checkEveryPoint.size(); i++)
	{
		int ret = checkEveryPoint[i];
		if (1 == ret)//表示在里面
		{
            offsetPoints.emplace_back(i);
		}
		//else//表示在外面
		//{
		//	offsetIndices.push_back(i);
		//}
	}

    int num = offsetPoints.size();
    int num_ = trainCenterPt.size()-(trainCenterPt_sample.size()- num-1)*100;
    if (num == trainCenterPt_sample.size())
        num_ = trainCenterPt.size() - (trainCenterPt_sample.size() - num) * 100;
    if (num == (trainCenterPt_sample.size() - 1))
        num++;
    for (int i = 0; i < num_; i++)
    {
       trainCenterPt.pop_back();
    }
    for (int i = 0; i < num; i++)
    {
        trainCenterPt_sample.pop_back();
    }
    offsetPoints.clear();
    
	pcl::PointCloud<pcl::PointXYZ>::Ptr left_train_pcd_(new pcl::PointCloud<pcl::PointXYZ>);
	pcl::PointCloud<pcl::PointXYZ>::Ptr right_train_pcd_(new pcl::PointCloud<pcl::PointXYZ>);
	pcl::PointCloud<pcl::PointXYZ>::Ptr center_train_pcd_(new pcl::PointCloud<pcl::PointXYZ>);
	for (int i = 0; i < trainCenterPt_sample.size(); i++)
	{
		pcl::PointXYZ p;
		p.x = trainCenterPt_sample[i][0][0];
		p.y = trainCenterPt_sample[i][0][1];
		p.z = trainCenterPt_sample[i][0][2];
		left_train_pcd_->push_back(p);
		p.x = trainCenterPt_sample[i][1][0];
		p.y = trainCenterPt_sample[i][1][1];
		p.z = trainCenterPt_sample[i][1][2];
		right_train_pcd_->push_back(p);
		p.x = trainCenterPt_sample[i][2][0];
		p.y = trainCenterPt_sample[i][2][1];
		p.z = trainCenterPt_sample[i][2][2];
		center_train_pcd_->push_back(p);
	}

	renderWidget_->removeShape("left_train_points");
	renderWidget_->removeShape("right_train_points");
	renderWidget_->removeShape("center_train_points");
	renderWidget_->addPoints(left_train_pcd_, "left_train_points", 255, 0, 0, 10);
	renderWidget_->addPoints(right_train_pcd_, "right_train_points", 255, 0, 0, 10);
	renderWidget_->addPoints(center_train_pcd_, "center_train_points", 0, 255, 0, 10);

	//PointCloudT outputCloud;
	//pcl::ExtractIndices<PointT> extract;
	//extract.setInputCloud(pointsFORpolyline);
	//extract.setIndices(pcl::make_shared<std::vector<int>>(offsetPoints));
	//extract.setNegative(true);
	//extract.filter(outputCloud);

	////pcl::copyPointCloud(outputCloud, *pointsFORpolyline);
	//renderWidget_->removeShape("polyline_points");

	//pcl::PointCloud<pcl::PointXYZ>::Ptr renderPoints(new pcl::PointCloud<pcl::PointXYZ>);
	//pcl::copyPointCloud(outputCloud, *renderPoints);
	//renderWidget_->addPoints(renderPoints, "polyline_points", 176, 255, 0, 6);

	selectedPolygon.clear();

	renderWidget_->toolManager->changeTool(CameraTool);
}

void lineplofit(vector<Vector2d>& points_list, int points_num, float a, float& b)
{
    float sum_x2 = 0.0;
    float sum_y = 0.0;
    float sum_x = 0.0;
    float sum_xy = 0.0;

    int num = points_num;

    int i;
    for (i = 0; i < num; ++i)
    {
        sum_x2 += points_list[i][0] * points_list[i][0];
        sum_y += points_list[i][1];
        sum_x += points_list[i][0];
        sum_xy += points_list[i][0] * points_list[i][1];
    }

    float tmp = num * sum_x2 - sum_x * sum_x;
    if (abs(tmp) > 0.000001f)
    {
        a = a;
        b = (sum_x2 * sum_y - sum_x * sum_xy) / tmp;
    }
    else
    {
        a = 0;
        b = 0;
    }
}

static void GetRansacRandomNum(int n, int num, int p[])
{
    int i = 0, j;


    int r = rand() % n;
    p[0] = r;
    i++;


    while (1)
    {
        int status = 1;
        r = rand() % n;


        for (j = 0; j < i; j++)
        {
            if (p[j] == r)
            {
                status = 0;
                break;
            }
        }


        if (status == 1)
        {
            p[i] = r;
            i++;
        }


        if (i == num)
            break;
    }
}

typedef Vector2d Point2f;

void RansacPolyfitLine(vector<Point2f> p, int iter_num, float alpha, float a, float& b)
{
    int r_idx[2];


    vector<Point2f> pick_p;


    srand((unsigned)time(NULL));


    int max_inline_num = 0;


    vector<Point2f> inline_p;
    vector<Point2f> max_inline_p;
    vector<float> d_list;


    int n = p.size();


    for (int i = 0; i < iter_num; i++)   //总共迭代iter_num次
    {
        GetRansacRandomNum(n, 2, r_idx);  //生成RANSAC_K个不重复的0~n-1的随机数


        pick_p.clear();
        //随机选择2个点
        for (int j = 0; j < 1; j++)
        {
            pick_p.push_back(p[r_idx[j]]);
        }


        float aa = a, bb = p[r_idx[0]][1] - aa * p[r_idx[0]][0];
        //使用以上随机选择的两个点来计算一条直线
        /*lineplofit(pick_p, 1, aa, bb);*/


        float mind = 99999999.9f;
        float maxd = -99999999.9f;
        d_list.clear();
        //计算所有点到以上计算直线的距离，并记录最大最小距离
        for (int j = 0; j < n; j++)
        {
            float d = abs(aa * p[j][0] - p[j][1] + bb) / sqrtf(aa * aa + 1.0f);
            d_list.push_back(d);
            /*mind = MIN(mind, d);
            maxd = MAX(maxd, d);*/
        }
        //根据0~1的α值和最大最小距离计算阈值
        float threld = alpha;


        inline_p.clear();
        for (int j = 0; j < n; j++)
        {
            //判断如果点距离小于阈值则将该点加入内点集合
            if (d_list[j] < threld)
            {
                inline_p.push_back(p[j]);
            }
        }
        //判断如果以上内点集合的点数大于历史最大内点数，则替换历史最大内点数集合
        if (max_inline_num < inline_p.size())
        {
            max_inline_num = inline_p.size();
            max_inline_p.swap(inline_p);
        }
    }
    //判断如果历史最大内点数大于等于2，则使用历史最大内点数集合来计算直线
    if (max_inline_num >= 1)
    {
        lineplofit(max_inline_p, max_inline_p.size(), a, b);
    }
    else  //否则RANSAC算法失败
    {
        a = 0;
        b = 0;
    }
}

void trainStation_::polygonMode_switchSelect()
{
    center_region.clear();

    vector<vector<Vector3d>> rail_center_lines;
    int index_1 = comboBox_5_currentIndex;
    if (index_1 == -1)
    {
        QMessageBox::information(NULL, "", "请选择轨道中线");
        return;
    }

    int index_2 = comboBox_6_currentIndex;
    if (index_2 == -1)
    {
        QMessageBox::information(NULL, "", "请选择轨道中线");
        return;
    }

    vector<int> flag_rail_id;
    flag_rail_id.push_back(index_1);
    flag_rail_id.push_back(index_2);

    pointsFORpolyline->clear();
    for (int i = 0; i < flag_rail_id.size(); i++)
    {
        MyCloudPtr newPcd;
        newPcd.reset(new MyCloud);

        for (int j = 0; j < differentRailCenterPoints[flag_rail_id[i]].size(); j++)
        {
            PointT pt;
            pt.x = differentRailCenterPoints[flag_rail_id[i]][j].points[0];
            pt.y = differentRailCenterPoints[flag_rail_id[i]][j].points[1];
            pt.z = differentRailCenterPoints[flag_rail_id[i]][j].points[2];
            pointsFORpolyline->push_back(pt);
        }
        PointCloudT::Ptr cloudIn_Prj(new PointCloudT);
        cloudIn_Prj->resize(pointsFORpolyline->points.size());

        //将点云和多边形投影到屏幕空间
#pragma omp parallel for
        for (int i = 0; i < pointsFORpolyline->points.size(); i++)
        {
            PointT pt = pointsFORpolyline->points[i];
            Vector2f window_cord = renderWidget_->camera->convert_3dTo2d(Eigen::Vector3f(pt.x, pt.y, pt.z));
            //Eigen::Vector4d window_cord;
            //camera1.cvtWindowCoordinates(pt, window_cord, proj * view);

            PointT pt_trans;
            pt_trans.x = window_cord.x();
            pt_trans.y = window_cord.y();

            cloudIn_Prj->points[i] = pt_trans;
        }

        //检测点是否在多边形内部（https://www.cnblogs.com/z-web-2017/p/10923985.html）
        double* PloyXarr = new double[selectedPolygon.size()];
        double* PloyYarr = new double[selectedPolygon.size()];
        for (int i = 0; i < selectedPolygon.size(); i++)
        {
            PloyXarr[i] = selectedPolygon[i].x;
            PloyYarr[i] = selectedPolygon[i].y;
        }

        std::vector<int> checkEveryPoint;
        checkEveryPoint.resize(cloudIn_Prj->points.size());

#pragma omp parallel for
        for (int i = 0; i < cloudIn_Prj->points.size(); i++)
        {
            checkEveryPoint[i] = MyTool::inOrNot1n(selectedPolygon.size(), PloyXarr, PloyYarr, cloudIn_Prj->points[i].x, cloudIn_Prj->points[i].y);
        }

        vector<Vector3d> rail_center_line;
        //vector<int> offsetIndices;
        for (int i = 0; i < checkEveryPoint.size(); i++)
        {
            int ret = checkEveryPoint[i];
            if (1 == ret)//表示在里面
            {
                offsetPoints.emplace_back(i);
                Vector3d rail_center_pt;
                rail_center_pt[0] = pointsFORpolyline->points[i].x;
                rail_center_pt[1] = pointsFORpolyline->points[i].y;
                rail_center_line.push_back(rail_center_pt);
            }
            //else//表示在外面
            //{
            //	offsetIndices.push_back(i);
            //}
        }
        rail_center_lines.push_back(rail_center_line);
        offsetPoints.clear();
        pointsFORpolyline->clear();
    }

    vector<Vector2d> p1;
    vector<Vector2d> p2;
    PointCloudT::Ptr cloud(new PointCloudT);
    cloud->resize(rail_center_lines[0].size());
    double sum_x = 0;
    double sum_y = 0;
    for (int i = 0; i < rail_center_lines[0].size(); i++)
    {
        cloud->points[i].x = rail_center_lines[0][i][0];
        cloud->points[i].y = rail_center_lines[0][i][1];
        cloud->points[i].z = 0;
        Vector2d p11;
        p11[0] = rail_center_lines[0][i][0];
        p11[1] = rail_center_lines[0][i][1];
        p1.push_back(p11);
    }

    PointCloudT::Ptr cloud_2(new PointCloudT);
    cloud_2->resize(rail_center_lines[1].size());
    for (int i = 0; i < rail_center_lines[1].size(); i++)
    {
        cloud_2->points[i].x = rail_center_lines[1][i][0];
        cloud_2->points[i].y = rail_center_lines[1][i][1];
        cloud_2->points[i].z = 0;

        sum_x += rail_center_lines[1][i][0];
        sum_y += rail_center_lines[1][i][1];
        Vector2d p22;
        p22[0] = rail_center_lines[1][i][0];
        p22[1] = rail_center_lines[1][i][1];
        p2.push_back(p22);

        double dis = sqrt((rail_center_lines[1][i][0] - rail_center_lines[1][0][0]) * (rail_center_lines[1][i][0] - rail_center_lines[1][0][0])
            + (rail_center_lines[1][i][1] - rail_center_lines[1][0][1]) * (rail_center_lines[1][i][1] - rail_center_lines[1][0][1]));
        /*if (dis > 10)
            break;*/
    }

    double x0 = sum_x / p2.size();
    double y0 = sum_y / p2.size();
    if (cloud->size() < 2 || cloud_2->size() < 2)
    {
        return;
    }

    pcl::SampleConsensusModelLine<PointT>::Ptr model_line(new pcl::SampleConsensusModelLine<PointT>(cloud));	//指定拟合点云与几何模型
    pcl::RandomSampleConsensus<PointT> ransac(model_line);	//创建随机采样一致性对象
    ransac.setDistanceThreshold(0.02);	//内点到模型的最大距离
    ransac.setMaxIterations(100000);		//最大迭代次数
    ransac.computeModel();				//执行RANSAC空间直线拟合

   // 模型参数
    Eigen::VectorXf coefficient;
    ransac.getModelCoefficients(coefficient);
    cout << "   (x - " << coefficient[0] << ") / " << coefficient[3]
        << " = (y - " << coefficient[1] << ") / " << coefficient[4]
        << " = (z - " << coefficient[2] << ") / " << coefficient[5]
        << endl;

    float L1_k = atan(coefficient[4] / coefficient[3]) + PI;
    float L2_k = L1_k + 0.08314;

    float a2 = tan(L2_k);
    float b2 = y0 - a2 * x0;

    sum_x = 0;
    sum_y = 0;
    double sum_xy = 0;
    double sum_xx = 0;
    for (int i = 0; i < rail_center_lines[1].size(); i++)
    {
        sum_x += rail_center_lines[1][i][0];
        sum_y += rail_center_lines[1][i][1];
        sum_xy += rail_center_lines[1][i][0] * rail_center_lines[1][i][1];
        sum_xx += rail_center_lines[1][i][0] * rail_center_lines[1][i][0];
    }
    double x_mean = sum_x / rail_center_lines[1].size();
    double y_mean = sum_y / rail_center_lines[1].size();
    double xy_mean = sum_xy / rail_center_lines[1].size();
    double xx_mean = sum_xx / rail_center_lines[1].size();
    double b2_ = y_mean - a2 * x_mean;

    pcl::PointXYZ cen, end;
    cen.x = 596014.728 - mycloud.offset.x();
    cen.y = 4358995.759 - mycloud.offset.y();
    cen.z = 8.414;
    end.x = cen.x + 500;
    end.y = a2 * end.x + cen.y - a2 * cen.x;
    end.z = 8.4140;

    /*pcl::PointCloud<pcl::PointXYZ>::Ptr cen_end(new pcl::PointCloud<pcl::PointXYZ>);
    cen_end->push_back(cen);
    cen_end->push_back(end);
    renderWidget_->addLines(cen_end,"s", 255, 0, 0, 1);*/

    /* RansacPolyfitLine(p1,100000,0.02,a2, b2);*/
    pcl::PointCloud<pcl::PointXY> cloud_22;
    Eigen::Vector2f coeff1;
    for (int i = 0; i < cloud_2->size(); i++)
    {
        pcl::PointXY p;
        p.x = cloud_2->points[i].x;
        p.y = cloud_2->points[i].y;
        cloud_22.push_back(p);
    }
    /* XG::modularFunction m;
     m.fittingLSline2d(cloud_22, coeff1);
     a2 = coeff1[0];
     b2 = coeff1[1];*/
    float a1 = coefficient[4] / coefficient[3];
    float b1 = -(coefficient[4] / coefficient[3]) * coefficient[0] + coefficient[1];

    double cross_x = (b2 - b1) / (a1 - a2);
    double cross_y = (a1 * (b2)-a2 * b1) / (a1 - a2);

    double cross_x_ = (b2_ - b1) / (a1 - a2);
    double cross_y_ = (a1 * (b2_)-a2 * b1) / (a1 - a2);


    pcl::PointXYZ cen1, end1;
    cen1.x = cross_x;
    cen1.y = cross_y;
    cen1.z = 8.414;
    end1.x = cen1.x + 500;
    end1.y = a2 * end1.x + cen1.y - a2 * cen1.x;
    end1.z = 8.4140;

    /* pcl::PointCloud<pcl::PointXYZ>::Ptr cen_end1(new pcl::PointCloud<pcl::PointXYZ>);
     cen_end1->push_back(cen1);
     cen_end1->push_back(end1);
     renderWidget_->addLines(cen_end1, "k", 255, 255, 0, 1);*/

    pcl::PointXYZ cen2, end2;
    cen2.x = cross_x_;
    cen2.y = cross_y_;
    cen2.z = 8.414;
    end2.x = cen2.x + 500;
    end2.y = a2 * end2.x + cen2.y - a2 * cen2.x;
    end2.z = 8.4140;

    /*pcl::PointCloud<pcl::PointXYZ>::Ptr cen_end2(new pcl::PointCloud<pcl::PointXYZ>);
    cen_end2->push_back(cen2);
    cen_end2->push_back(end2);
    renderWidget_->addLines(cen_end2, "m", 255, 0, 255, 1);*/

    pcl::SampleConsensusModelLine<PointT>::Ptr model_line_2(new pcl::SampleConsensusModelLine<PointT>(cloud_2));	//指定拟合点云与几何模型
    pcl::RandomSampleConsensus<PointT> ransac_2(model_line_2);	//创建随机采样一致性对象
    ransac_2.setDistanceThreshold(0.02);	//内点到模型的最大距离
    ransac_2.setMaxIterations(100000);		//最大迭代次数
    ransac_2.computeModel();				//执行RANSAC空间直线拟合

   // 模型参数
    Eigen::VectorXf coefficient_2;
    ransac_2.getModelCoefficients(coefficient_2);
    cout << "   (x - " << coefficient_2[0] << ") / " << coefficient_2[3]
        << " = (y - " << coefficient_2[1] << ") / " << coefficient_2[4]
        << " = (z - " << coefficient_2[2] << ") / " << coefficient_2[5]
        << endl;

    Vector3f L1;
    Vector3f L2;
    L1[0] = coefficient[0] - (coefficient[3] / coefficient[4]) * coefficient[1];
    L1[1] = (coefficient[4] / coefficient[3]) * coefficient[0] - coefficient[1];
    L1[2] = 0;
    L2[0] = coefficient_2[0] - (coefficient_2[3] / coefficient_2[4]) * coefficient_2[1];
    L2[1] = (coefficient_2[4] / coefficient_2[3]) * coefficient_2[0] - coefficient_2[1];
    L2[2] = 0;

    if (L1.dot(L2) < 0)
        L2 = -L2;
    float ang = pcl::getAngle3D(L1, L2, true);
    std::cout << "ang:" << ang << endl;

    /*double a1 = 1 / coefficient[3];
    double b1 = -1 / coefficient[4];
    double c1 = (coefficient[1] / coefficient[4]) - (coefficient[0] / coefficient[3]);
    double a2 = 1 / coefficient_2[3];
    double b2 = -1 / coefficient_2[4];
    double c2 = (coefficient_2[1] / coefficient_2[4]) - (coefficient_2[0] / coefficient_2[3]);*/

    /*double cross_x = (c2 * b1 - c1 * b2) / (a1 * b2 - a2 * b1);
    double cross_y = (c1 * a2 - c2 * a1) / (a1 * b2 - a2 * b1);*/

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_(new pcl::PointCloud<pcl::PointXYZ>);
    cloud_->points.resize(differentRailCenterPoints[0].size());
    for (int i = 0; i < differentRailCenterPoints[0].size(); i++)
    {
        cloud_->points[i].x = differentRailCenterPoints[0][i].points[0];
        cloud_->points[i].y = differentRailCenterPoints[0][i].points[1];
        cloud_->points[i].z = 0;
    }
    pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
    std::vector<int> ptIdxByKNN(1);      //存储查询点近邻索引
    std::vector<float> ptKNN(1); 		 //存储近邻点对应距离平方
    kdtree.setInputCloud(cloud_);//设置搜索空间


    pcl::PointXYZ using_point;
    using_point.x = cross_x;
    using_point.y = cross_y;
    using_point.z = 0;

    int n = kdtree.nearestKSearch(using_point, 1, ptIdxByKNN, ptKNN);

    double cross_z = differentRailCenterPoints[0][ptIdxByKNN[0]].points[2];

    pcl::PointXYZ crossPt;
    crossPt.x = cross_x;
    crossPt.y = cross_y;
    crossPt.z = cross_z;

    /********************************************************绘制岔心大致区域*****************************************************/
    PointCloudT::Ptr cloud_line_1(new PointCloudT);
    cloud_line_1->resize(differentRailCenterPoints[1].size());
    for (int i = 0; i < differentRailCenterPoints[1].size(); i++)
    {
        cloud_line_1->points[i].x = differentRailCenterPoints[1][i].points[0];
        cloud_line_1->points[i].y = differentRailCenterPoints[1][i].points[1];
        cloud_line_1->points[i].z = differentRailCenterPoints[1][i].points[2];
    }

    pcl::SampleConsensusModelLine<PointT>::Ptr model_line_1(new pcl::SampleConsensusModelLine<PointT>(cloud_line_1));	//指定拟合点云与几何模型
    pcl::RandomSampleConsensus<PointT> ransac_1(model_line_1);	//创建随机采样一致性对象
    ransac_1.setDistanceThreshold(0.02);	//内点到模型的最大距离
    ransac_1.setMaxIterations(10000);		//最大迭代次数
    ransac_1.computeModel();				//执行RANSAC空间直线拟合

   // 模型参数
    Eigen::VectorXf coefficient_1;
    ransac_1.getModelCoefficients(coefficient_1);
    cout << "   (x - " << coefficient_1[0] << ") / " << coefficient_1[3]
        << " = (y - " << coefficient_1[1] << ") / " << coefficient_1[4]
        << " = (z - " << coefficient_1[2] << ") / " << coefficient_1[5]
        << endl;

    coefficient_1[0] = coefficient_1[3];
    coefficient_1[1] = coefficient_1[4];
    coefficient_1[2] = coefficient_1[5];

    Vector3d normal_fit;
    normal_fit[0] = coefficient_1[0] / sqrt(coefficient_1[0] * coefficient_1[0] + coefficient_1[1] * coefficient_1[1] + coefficient_1[2] * coefficient_1[2]);
    normal_fit[1] = coefficient_1[1] / sqrt(coefficient_1[0] * coefficient_1[0] + coefficient_1[1] * coefficient_1[1] + coefficient_1[2] * coefficient_1[2]);
    normal_fit[2] = coefficient_1[2] / sqrt(coefficient_1[0] * coefficient_1[0] + coefficient_1[1] * coefficient_1[1] + coefficient_1[2] * coefficient_1[2]);

    Vector3d chuizhi_normal;
    chuizhi_normal[0] = -normal_fit[1];
    chuizhi_normal[1] = normal_fit[0];
    chuizhi_normal[1] = 0;

    Vector3d pp1;
    pp1[0] = cross_x + chuizhi_normal[0] / sqrt(chuizhi_normal[0] * chuizhi_normal[0] + chuizhi_normal[1] * chuizhi_normal[1]);
    pp1[1] = cross_y + chuizhi_normal[1] / sqrt(chuizhi_normal[0] * chuizhi_normal[0] + chuizhi_normal[1] * chuizhi_normal[1]);
    pp1[2] = cross_z;

    Vector3d pp2;
    pp2[0] = cross_x - chuizhi_normal[0] / sqrt(chuizhi_normal[0] * chuizhi_normal[0] + chuizhi_normal[1] * chuizhi_normal[1]);
    pp2[1] = cross_y - chuizhi_normal[1] / sqrt(chuizhi_normal[0] * chuizhi_normal[0] + chuizhi_normal[1] * chuizhi_normal[1]);
    pp2[2] = cross_z;

    Vector3d pp3;
    pp3[0] = pp1[0] + 2 * normal_fit[0] / sqrt(normal_fit[0] * normal_fit[0] + normal_fit[1] * normal_fit[1]);
    pp3[1] = pp1[1] + 2 * normal_fit[1] / sqrt(normal_fit[0] * normal_fit[0] + normal_fit[1] * normal_fit[1]);
    pp3[2] = pp1[2];

    Vector3d pp4;
    pp4[0] = pp1[0] - 2 * normal_fit[0] / sqrt(normal_fit[0] * normal_fit[0] + normal_fit[1] * normal_fit[1]);
    pp4[1] = pp1[1] - 2 * normal_fit[1] / sqrt(normal_fit[0] * normal_fit[0] + normal_fit[1] * normal_fit[1]);
    pp4[2] = pp1[2];

    Vector3d pp5;
    pp5[0] = pp2[0] + 2 * normal_fit[0] / sqrt(normal_fit[0] * normal_fit[0] + normal_fit[1] * normal_fit[1]);
    pp5[1] = pp2[1] + 2 * normal_fit[1] / sqrt(normal_fit[0] * normal_fit[0] + normal_fit[1] * normal_fit[1]);
    pp5[2] = pp2[2];

    Vector3d pp6;
    pp6[0] = pp2[0] - 2 * normal_fit[0] / sqrt(normal_fit[0] * normal_fit[0] + normal_fit[1] * normal_fit[1]);
    pp6[1] = pp2[1] - 2 * normal_fit[1] / sqrt(normal_fit[0] * normal_fit[0] + normal_fit[1] * normal_fit[1]);
    pp6[2] = pp2[2];

    pcl::PointXYZ pcen, pend;
    pcen.x = pp3[0];
    pcen.y = pp3[1];
    pcen.z = pp3[2];
    pend.x = pp4[0];
    pend.y = pp4[1];
    pend.z = pp4[2];
    pcl::PointCloud<pcl::PointXYZ>::Ptr pcen_end(new pcl::PointCloud<pcl::PointXYZ>);
    pcen_end->push_back(pcen);
    pcen_end->push_back(pend);
    renderWidget_->addLines(pcen_end, "line1", 255, 0, 0, 5);

    vector<vector<double>>pL1;
    vector<double> pL1_cen, pL1_end;
    pL1_cen.push_back(pcen.x + mycloud.offset.x());
    pL1_cen.push_back(pcen.y + mycloud.offset.y());
    pL1_cen.push_back(pcen.z + mycloud.offset.z());
    pL1_end.push_back(pend.x + mycloud.offset.x());
    pL1_end.push_back(pend.y + mycloud.offset.y());
    pL1_end.push_back(pend.z + mycloud.offset.z());
    pL1.push_back(pL1_cen);
    pL1.push_back(pL1_end);
    center_region.push_back(pL1);

    pcl::PointXYZ pcen2, pend2;
    pcen2.x = pp4[0];
    pcen2.y = pp4[1];
    pcen2.z = pp4[2];
    pend2.x = pp6[0];
    pend2.y = pp6[1];
    pend2.z = pp6[2];
    pcl::PointCloud<pcl::PointXYZ>::Ptr pcen2_end2(new pcl::PointCloud<pcl::PointXYZ>);
    pcen2_end2->push_back(pcen2);
    pcen2_end2->push_back(pend2);
    renderWidget_->addLines(pcen2_end2, "line2", 255, 0, 0, 5);

    vector<vector<double>>pL2;
    vector<double> pL2_cen, pL2_end;
    pL2_cen.push_back(pcen2.x + mycloud.offset.x());
    pL2_cen.push_back(pcen2.y + mycloud.offset.y());
    pL2_cen.push_back(pcen2.z + mycloud.offset.z());
    pL2_end.push_back(pend2.x + mycloud.offset.x());
    pL2_end.push_back(pend2.y + mycloud.offset.y());
    pL2_end.push_back(pend2.z + mycloud.offset.z());
    pL2.push_back(pL2_cen);
    pL2.push_back(pL2_end);
    center_region.push_back(pL2);

    pcl::PointXYZ pcen3, pend3;
    pcen3.x = pp6[0];
    pcen3.y = pp6[1];
    pcen3.z = pp6[2];
    pend3.x = pp5[0];
    pend3.y = pp5[1];
    pend3.z = pp5[2];
    pcl::PointCloud<pcl::PointXYZ>::Ptr pcen3_end3(new pcl::PointCloud<pcl::PointXYZ>);
    pcen3_end3->push_back(pcen3);
    pcen3_end3->push_back(pend3);
    renderWidget_->addLines(pcen3_end3, "line3", 255, 0, 0, 5);

    vector<vector<double>>pL3;
    vector<double> pL3_cen, pL3_end;
    pL3_cen.push_back(pcen3.x + mycloud.offset.x());
    pL3_cen.push_back(pcen3.y + mycloud.offset.y());
    pL3_cen.push_back(pcen3.z + mycloud.offset.z());
    pL3_end.push_back(pend3.x + mycloud.offset.x());
    pL3_end.push_back(pend3.y + mycloud.offset.y());
    pL3_end.push_back(pend3.z + mycloud.offset.z());
    pL3.push_back(pL3_cen);
    pL3.push_back(pL3_end);
    center_region.push_back(pL3);

    pcl::PointXYZ pcen4, pend4;
    pcen4.x = pp5[0];
    pcen4.y = pp5[1];
    pcen4.z = pp5[2];
    pend4.x = pp3[0];
    pend4.y = pp3[1];
    pend4.z = pp3[2];
    pcl::PointCloud<pcl::PointXYZ>::Ptr pcen4_end4(new pcl::PointCloud<pcl::PointXYZ>);
    pcen4_end4->push_back(pcen4);
    pcen4_end4->push_back(pend4);
    renderWidget_->addLines(pcen4_end4, "line4", 255, 0, 0, 5);

    vector<vector<double>>pL4;
    vector<double> pL4_cen, pL4_end;
    pL4_cen.push_back(pcen4.x + mycloud.offset.x());
    pL4_cen.push_back(pcen4.y + mycloud.offset.y());
    pL4_cen.push_back(pcen4.z + mycloud.offset.z());
    pL4_end.push_back(pend4.x + mycloud.offset.x());
    pL4_end.push_back(pend4.y + mycloud.offset.y());
    pL4_end.push_back(pend4.z + mycloud.offset.z());
    pL4.push_back(pL4_cen);
    pL4.push_back(pL4_end);
    center_region.push_back(pL4);


    Vector3d normal_direction;
    normal_direction[0] = differentRailCenterPoints[1][100].points[0] - differentRailCenterPoints[1][0].points[0];
    normal_direction[1] = differentRailCenterPoints[1][100].points[1] - differentRailCenterPoints[1][0].points[1];
    normal_direction[2] = differentRailCenterPoints[1][100].points[2] - differentRailCenterPoints[1][0].points[2];

    double flag_direction = 0;
    flag_direction = normal_direction[0] * normal_fit[0] + normal_direction[1] * normal_fit[1];

    if (flag_direction < 0)
    {
        normal_fit[0] = -normal_fit[0];
        normal_fit[1] = -normal_fit[1];
        normal_fit[2] = -normal_fit[2];
    }

    Vector3d pp7;
    pp7[0] = pp3[0] + 20 * normal_fit[0] / sqrt(normal_fit[0] * normal_fit[0] + normal_fit[1] * normal_fit[1]);
    pp7[1] = pp3[1] + 20 * normal_fit[1] / sqrt(normal_fit[0] * normal_fit[0] + normal_fit[1] * normal_fit[1]);
    pp7[2] = pp3[2];

    Vector3d pp8;
    pp8[0] = pp4[0] + 20 * normal_fit[0] / sqrt(normal_fit[0] * normal_fit[0] + normal_fit[1] * normal_fit[1]);
    pp8[1] = pp4[1] + 20 * normal_fit[1] / sqrt(normal_fit[0] * normal_fit[0] + normal_fit[1] * normal_fit[1]);
    pp8[2] = pp4[2];

    Vector3d pp9;
    pp9[0] = pp5[0] + 20 * normal_fit[0] / sqrt(normal_fit[0] * normal_fit[0] + normal_fit[1] * normal_fit[1]);
    pp9[1] = pp5[1] + 20 * normal_fit[1] / sqrt(normal_fit[0] * normal_fit[0] + normal_fit[1] * normal_fit[1]);
    pp9[2] = pp5[2];

    Vector3d pp10;
    pp10[0] = pp6[0] + 20 * normal_fit[0] / sqrt(normal_fit[0] * normal_fit[0] + normal_fit[1] * normal_fit[1]);
    pp10[1] = pp6[1] + 20 * normal_fit[1] / sqrt(normal_fit[0] * normal_fit[0] + normal_fit[1] * normal_fit[1]);
    pp10[2] = pp6[2];

    pcl::PointXYZ pcen5, pend5;
    pcen5.x = pp7[0];
    pcen5.y = pp7[1];
    pcen5.z = pp7[2];
    pend5.x = pp8[0];
    pend5.y = pp8[1];
    pend5.z = pp8[2];
    pcl::PointCloud<pcl::PointXYZ>::Ptr pcen_end5(new pcl::PointCloud<pcl::PointXYZ>);
    pcen_end5->push_back(pcen5);
    pcen_end5->push_back(pend5);
    renderWidget_->addLines(pcen_end5, "line5", 255, 0, 0, 5);

    vector<vector<double>>pL5;
    vector<double> pL5_cen, pL5_end;
    pL5_cen.push_back(pcen5.x + mycloud.offset.x());
    pL5_cen.push_back(pcen5.y + mycloud.offset.y());
    pL5_cen.push_back(pcen5.z + mycloud.offset.z());
    pL5_end.push_back(pend5.x + mycloud.offset.x());
    pL5_end.push_back(pend5.y + mycloud.offset.y());
    pL5_end.push_back(pend5.z + mycloud.offset.z());
    pL5.push_back(pL5_cen);
    pL5.push_back(pL5_end);
    center_region.push_back(pL5);

    pcl::PointXYZ pcen6, pend6;
    pcen6.x = pp8[0];
    pcen6.y = pp8[1];
    pcen6.z = pp8[2];
    pend6.x = pp10[0];
    pend6.y = pp10[1];
    pend6.z = pp10[2];
    pcl::PointCloud<pcl::PointXYZ>::Ptr pcen6_end6(new pcl::PointCloud<pcl::PointXYZ>);
    pcen6_end6->push_back(pcen6);
    pcen6_end6->push_back(pend6);
    renderWidget_->addLines(pcen6_end6, "line6", 255, 0, 0, 5);

    vector<vector<double>>pL6;
    vector<double> pL6_cen, pL6_end;
    pL6_cen.push_back(pcen6.x + mycloud.offset.x());
    pL6_cen.push_back(pcen6.y + mycloud.offset.y());
    pL6_cen.push_back(pcen6.z + mycloud.offset.z());
    pL6_end.push_back(pend6.x + mycloud.offset.x());
    pL6_end.push_back(pend6.y + mycloud.offset.y());
    pL6_end.push_back(pend6.z + mycloud.offset.z());
    pL6.push_back(pL6_cen);
    pL6.push_back(pL6_end);
    center_region.push_back(pL6);

    pcl::PointXYZ pcen7, pend7;
    pcen7.x = pp10[0];
    pcen7.y = pp10[1];
    pcen7.z = pp10[2];
    pend7.x = pp9[0];
    pend7.y = pp9[1];
    pend7.z = pp9[2];
    pcl::PointCloud<pcl::PointXYZ>::Ptr pcen7_end7(new pcl::PointCloud<pcl::PointXYZ>);
    pcen7_end7->push_back(pcen7);
    pcen7_end7->push_back(pend7);
    renderWidget_->addLines(pcen7_end7, "line7", 255, 0, 0, 5);

    vector<vector<double>>pL7;
    vector<double> pL7_cen, pL7_end;
    pL7_cen.push_back(pcen7.x + mycloud.offset.x());
    pL7_cen.push_back(pcen7.y + mycloud.offset.y());
    pL7_cen.push_back(pcen7.z + mycloud.offset.z());
    pL7_end.push_back(pend7.x + mycloud.offset.x());
    pL7_end.push_back(pend7.y + mycloud.offset.y());
    pL7_end.push_back(pend7.z + mycloud.offset.z());
    pL7.push_back(pL7_cen);
    pL7.push_back(pL7_end);
    center_region.push_back(pL7);

    pcl::PointXYZ pcen8, pend8;
    pcen8.x = pp9[0];
    pcen8.y = pp9[1];
    pcen8.z = pp9[2];
    pend8.x = pp7[0];
    pend8.y = pp7[1];
    pend8.z = pp7[2];
    pcl::PointCloud<pcl::PointXYZ>::Ptr pcen8_end8(new pcl::PointCloud<pcl::PointXYZ>);
    pcen8_end8->push_back(pcen8);
    pcen8_end8->push_back(pend8);
    renderWidget_->addLines(pcen8_end8, "line8", 255, 0, 0, 5);

    vector<vector<double>>pL8;
    vector<double> pL8_cen, pL8_end;
    pL8_cen.push_back(pcen8.x + mycloud.offset.x());
    pL8_cen.push_back(pcen8.y + mycloud.offset.y());
    pL8_cen.push_back(pcen8.z + mycloud.offset.z());
    pL8_end.push_back(pend8.x + mycloud.offset.x());
    pL8_end.push_back(pend8.y + mycloud.offset.y());
    pL8_end.push_back(pend8.z + mycloud.offset.z());
    pL8.push_back(pL8_cen);
    pL8.push_back(pL8_end);
    center_region.push_back(pL8);

    /******************************************************************************************************************************/
    regionCenterPt[0] = cross_x + 20 * normal_fit[0] / sqrt(normal_fit[0] * normal_fit[0] + normal_fit[1] * normal_fit[1]) + mycloud.offset.x();
    regionCenterPt[1] = cross_y + 20 * normal_fit[1] / sqrt(normal_fit[0] * normal_fit[0] + normal_fit[1] * normal_fit[1]) + mycloud.offset.y();
    regionCenterPt[2] = cross_z + mycloud.offset.z();


    using_point.z = cross_z;
    std::cout << "cross_x:" << cross_x << "cross_y:" << cross_y << endl;
    pcl::PointCloud<pcl::PointXYZ>::Ptr selectPoint(new pcl::PointCloud<pcl::PointXYZ>);
    selectPoint->points.push_back(using_point);
    renderWidget_->removeShape("clicked_points_cross");
    renderWidget_->addPoints(selectPoint, "clicked_points_cross", 255, 85, 255, 10);
    pcl::PointCloud<pcl::PointXYZ>::Ptr selectPoint_true(new pcl::PointCloud<pcl::PointXYZ>);
    selectPoint_true->points.push_back(crossPt);
    renderWidget_->removeShape("selectPoint_true");
    renderWidget_->addPoints(selectPoint_true, "selectPoint_true", 255, 0, 255, 12);

    switchCenterPoint switchCPt;
    switchCPt.points[0] = using_point.x;
    switchCPt.points[1] = using_point.y;
    switchCPt.points[2] = using_point.z;
    switchCPt.dis = differentRailCenterPoints[0][ptIdxByKNN[0]].dis;
    switchCenterPoints.push_back(switchCPt);

    selectedPolygon.clear();
    renderWidget_->toolManager->changeTool(CameraTool);
}

void trainStation_::deleteOffsetPointsUndo()
{
	this->disconnect(viewerEvent_callback);

	offsetPoints.clear();
	selectedPolygon.clear();

	if (renderWidget_->toolManager->getToolType() != CameraTool)
	{
		renderWidget_->toolManager->changeTool(CameraTool);
	}

	renderWidget_->removeShape("clicked_points");
	renderWidget_->removeShape("polyline_points");

	pcl::PointCloud<pcl::PointXYZ>::Ptr renderPoints(new pcl::PointCloud<pcl::PointXYZ>);
	pcl::copyPointCloud(*pointsFORpolyline, *renderPoints);
	renderWidget_->addPoints(renderPoints, "polyline_points", 176, 255, 0, 6);
}

void trainStation_::intersetEdit()//之前为生成轨道线密集点云 现改为生成轨道中心点
{
    renderWidget_->removeShape("clicked_points");

    if (seed_points.size() != 4)
    {
        QMessageBox::information(NULL, "", "请重新选择种子点！" + QString::number(seed_points.size()));
        seed_points.clear();
        return;
    }

    mDialog = new QProgressDialog(this);
    emit processing();

    if (renderWidget_->toolManager->getToolType() != CameraTool)
    {
        renderWidget_->toolManager->changeTool(CameraTool);
    }

    renderWidget_->removeShape("polyline_points");

    if (trainCenterPt.size() > 0)
    {
        seedPointClouds.points.clear();
        seedPointClouds.points.emplace_back(seed_points[0]);
        seedPointClouds.points.emplace_back(seed_points[2]);

        PointT pt1, pt2;
        pcl::copyPoint(seedPointClouds.points[0], pt1);
        pcl::copyPoint(seedPointClouds.points[1], pt2);

        Eigen::Vector3f ref_direc;
        ref_direc << pt2.x - pt1.x, pt2.y - pt1.y, 0;
        getMidPoint(pt2, mycloud, ref_direc);
        pcl::copyPoint(pt2, seedPointClouds.points[1]);

        Vector3f v_b;
        Vector3f v_a;

        int trainCenterPt_num = trainCenterPt_sample.size();
        v_b[0] = trainCenterPt_sample[trainCenterPt_num - 1][0][0] - trainCenterPt_sample[trainCenterPt_num - 2][0][0];
        v_b[1] = trainCenterPt_sample[trainCenterPt_num - 1][0][1] - trainCenterPt_sample[trainCenterPt_num - 2][0][1];
        v_b[2] = trainCenterPt_sample[trainCenterPt_num - 1][0][2] - trainCenterPt_sample[trainCenterPt_num - 2][0][2];
        v_a[0] = pt2.x - pt1.x;
        v_a[1] = pt2.y - pt1.y;
        v_a[2] = pt2.z - pt1.z;
        if (v_b.dot(v_a) < 0)
            v_b = -v_b;
        float ang = pcl::getAngle3D(v_a, v_b, true);
        cout << "ang:" << ang << endl;
        if (ang > 20)
        {
            QMessageBox::information(NULL, "", "种子点方向偏差太大！请重新选择" + QString::number(seed_points.size()));
            seed_points.clear();
            return;
        }

        renderWidget_->removeShape("left_train_points");
        renderWidget_->removeShape("right_train_points");
        renderWidget_->removeShape("center_train_points");
        renderWidget_->removeShape("left_train_points123");

        generateSamplePointLine();//生成左轨采样点
        seedPointClouds.points.clear();
    }
    else
    {
        seedPointClouds.points.clear();
        seedPointClouds.points.emplace_back(seed_points[0]);
        seedPointClouds.points.emplace_back(seed_points[1]);
        generateSamplePointLine();//生成左轨采样点
        seedPointClouds.points.clear();
    }

    if (trainCenterPt.size() > 0)
    {
        seedPointClouds.points.emplace_back(seed_points[1]);
        seedPointClouds.points.emplace_back(seed_points[3]);
        PointT pt1, pt2;
        pcl::copyPoint(seedPointClouds.points[0], pt1);
        pcl::copyPoint(seedPointClouds.points[1], pt2);

        Eigen::Vector3f ref_direc;
        ref_direc << pt2.x - pt1.x, pt2.y - pt1.y, 0;
        getMidPoint(pt2, mycloud, ref_direc);
        pcl::copyPoint(pt2, seedPointClouds.points[1]);
    }
    else
    {
        /*****************************找右轨起点***************************/
        PointT pt1, pt2;
        Vector3f v, h;
        v[0] = left_train_sample[100][0] - left_train_sample[0][0];
        v[1] = left_train_sample[100][1] - left_train_sample[0][1];
        v[2] = 0;
        h[0] = -v[1];
        h[1] = v[0];
        h[2] = 0;
        double cross = v[0] * h[1] - v[1] * h[0];
        if (cross > 0)
            h = -h;
        pt1.x = left_train_sample[0][0] + 1.5 * h[0] / sqrt(h[0] * h[0] + h[1] * h[1]);
        pt1.y = left_train_sample[0][1] + 1.5 * h[1] / sqrt(h[0] * h[0] + h[1] * h[1]);
        pt1.z = left_train_sample[0][2];
        pt2.x = left_train_sample[100][0] + 1.5 * h[0] / sqrt(h[0] * h[0] + h[1] * h[1]);
        pt2.y = left_train_sample[100][1] + 1.5 * h[1] / sqrt(h[0] * h[0] + h[1] * h[1]);
        pt2.z = left_train_sample[100][2];
        Eigen::Vector3f ref_direc;
        ref_direc << pt2.x - pt1.x, pt2.y - pt1.y, 0;
        getMidPoint(pt1, mycloud, ref_direc);
        getMidPoint(pt2, mycloud, ref_direc);
        pt1.x = left_train_sample[0][0] + 1.5 * h[0] / sqrt(h[0] * h[0] + h[1] * h[1]);
        pt1.y = left_train_sample[0][1] + 1.5 * h[1] / sqrt(h[0] * h[0] + h[1] * h[1]);
        pt2.x = left_train_sample[100][0] + 1.5 * h[0] / sqrt(h[0] * h[0] + h[1] * h[1]);
        pt2.y = left_train_sample[100][1] + 1.5 * h[1] / sqrt(h[0] * h[0] + h[1] * h[1]);
        seed_points[2].x = pt1.x;
        seed_points[2].y = pt1.y;
        seed_points[2].z = pt1.z;
        seed_points[3].x = pt2.x;
        seed_points[3].y = pt2.y;
        seed_points[3].z = pt2.z;
        seedPointClouds.points.emplace_back(seed_points[2]);
        seedPointClouds.points.emplace_back(seed_points[3]);
    }

    renderWidget_->removeShape("right_train_points1234");
    generatePoints_right();//生成右轨采样点
    leftTrailPtOptmize();//左轨采样点优化
    rightTrailPtOptmize();//右轨采样点优化

    left_train_stake.clear();
    right_train_stake.clear();
    stakeID_distance.clear();

    if (trainCenterPt.size() == 0)
        left_train_stake.push_back(left_train[0]);
    double dis = 0;
    for (int i = 1; i < left_train.size(); i++)//先找左轨的桩点
    {
        dis += sqrt((left_train[i][0] - left_train[i - 1][0]) * (left_train[i][0] - left_train[i - 1][0]) + (left_train[i][1] - left_train[i - 1][1]) * (left_train[i][1] - left_train[i - 1][1]));
        train_length += dis;//计算轨道全长
        if (/*abs(dis-0.5)<0.005*/1)
        {
            left_train_stake.push_back(left_train[i]);//左轨桩点
            dis = 0;
        }
    }

    if (trainCenterPt.size() == 0)
        left_train_stake_1.push_back(left_train[0]);
    double dis1 = 0;

    for (int i = 1; i < left_train.size(); i++)//先找左轨的桩点
    {
        dis1 += sqrt((left_train[i][0] - left_train[i - 1][0]) * (left_train[i][0] - left_train[i - 1][0]) + (left_train[i][1] - left_train[i - 1][1]) * (left_train[i][1] - left_train[i - 1][1]));
        train_length += dis1;//计算轨道全长
        if (abs(dis1 - 1) < 0.009)
        {
            left_train_stake_1.push_back(left_train[i]);//左轨桩点
            dis1 = 0;
        }
    }

    pcl::PointCloud<PointT>::Ptr clouds_track(new pcl::PointCloud<PointT>);
    clouds_track->width = right_train.size();
    clouds_track->height = 1;
    clouds_track->resize(right_train.size());
    for (long j = 0; j < right_train.size(); j++)
    {
        clouds_track->points[j].x = right_train[j][0];
        clouds_track->points[j].y = right_train[j][1];
        clouds_track->points[j].z = 0;
    }
    pcl::KdTreeFLANN<PointT>kdtree_3;
    kdtree_3.setInputCloud(clouds_track);
    // 在半径r内搜索近邻
    std::vector<int> pointIdxRadiusSearch_3;
    std::vector<float> pointRadiusSquaredDistance_3;
    double radius_3 = 3.0;
    int id = 1;
    int count = 0;
    vector<vector<Vector3d>> true_stake;
    for (long i = 0; i < left_train_stake.size(); i++)
    {
        Vector3d point;
        vector<Vector3d> left_right;
        PointT searchPoint2;
        searchPoint2.x = left_train_stake[i][0];
        searchPoint2.y = left_train_stake[i][1];
        searchPoint2.z = 0;
        if (kdtree_3.radiusSearch(searchPoint2, radius_3, pointIdxRadiusSearch_3, pointRadiusSquaredDistance_3) > 0)
        {
            double mindis = 1000000;
            int index = 0;
            int flag = 0;
            for (int j = 0; j < pointRadiusSquaredDistance_3.size(); j++)
            {
                if (pointRadiusSquaredDistance_3[j] < mindis && pointRadiusSquaredDistance_3[j] < 1.525 && pointRadiusSquaredDistance_3[j] > 1.485)
                {
                    mindis = pointRadiusSquaredDistance_3[j];
                    index = j;
                    flag = 1;
                }
            }
            /*if (flag == 0)
                cout <<"flag:" <<flag << endl;*/
            point = right_train[pointIdxRadiusSearch_3[index]];
            left_right.push_back(left_train_stake[i]);
            left_right.push_back(point);
            true_stake.push_back(left_right);
            pointIdxRadiusSearch_3.clear();
            pointRadiusSquaredDistance_3.clear();
        }
    }//不一定每个左桩点都能找到配对的右桩点
    left_train_stake.clear();
    for (int i = 0; i < true_stake.size(); i++)
    {
        left_train_stake.push_back(true_stake[i][0]);
        right_train_stake.push_back(true_stake[i][1]);
    }

    pcl::PointCloud<PointT>::Ptr clouds_track_left(new pcl::PointCloud<PointT>);
    clouds_track_left->width = left_train_sample.size();
    clouds_track_left->height = 1;
    clouds_track_left->resize(left_train_sample.size());
    for (long j = 0; j < left_train_sample.size(); j++)
    {
        clouds_track_left->points[j].x = left_train_sample[j][0];
        clouds_track_left->points[j].y = left_train_sample[j][1];
        clouds_track_left->points[j].z = 0;
    }
    pcl::KdTreeFLANN<PointT>kdtree_left;
    kdtree_left.setInputCloud(clouds_track_left);

    // 在半径r内搜索近邻
    std::vector<int> pointIdxRadiusSearch_left;
    std::vector<float> pointRadiusSquaredDistance_left;
    double radius_left = 5.0;
    for (long i = 0; i < left_train_stake.size(); i++)
    {
        PointT searchPoint2;
        searchPoint2.x = left_train_stake[i][0];
        searchPoint2.y = left_train_stake[i][1];
        searchPoint2.z = 0;
        if (kdtree_left.radiusSearch(searchPoint2, radius_left, pointIdxRadiusSearch_left, pointRadiusSquaredDistance_left) > 0)
        {
            double z_sum = 0;
            for (int j = 0; j < pointRadiusSquaredDistance_left.size(); j++)
            {
                z_sum += left_train_sample[pointIdxRadiusSearch_left[j]][2];
            }
            left_train_stake[i][2] = z_sum / pointRadiusSquaredDistance_left.size();
        }
    }//求取左轨桩点z

    pcl::PointCloud<PointT>::Ptr clouds_track_right(new pcl::PointCloud<PointT>);
    clouds_track_right->width = right_train_sample.size();
    clouds_track_right->height = 1;
    clouds_track_right->resize(right_train_sample.size());
    for (long j = 0; j < right_train_sample.size(); j++)
    {
        clouds_track_right->points[j].x = right_train_sample[j][0];
        clouds_track_right->points[j].y = right_train_sample[j][1];
        clouds_track_right->points[j].z = 0;
    }
    pcl::KdTreeFLANN<PointT>kdtree_right;
    kdtree_right.setInputCloud(clouds_track_right);
    // 在半径r内搜索近邻
    std::vector<int> pointIdxRadiusSearch_right;
    std::vector<float> pointRadiusSquaredDistance_right;
    double radius_right = 5.0;
    for (long i = 0; i < right_train_stake.size(); i++)
    {
        PointT searchPoint2;
        searchPoint2.x = right_train_stake[i][0];
        searchPoint2.y = right_train_stake[i][1];
        searchPoint2.z = 0;
        if (kdtree_right.radiusSearch(searchPoint2, radius_right, pointIdxRadiusSearch_right, pointRadiusSquaredDistance_right) > 0)
        {
            double z_sum = 0;
            for (int j = 0; j < pointRadiusSquaredDistance_right.size(); j++)
            {
                z_sum += right_train_sample[pointIdxRadiusSearch_right[j]][2];
            }
            right_train_stake[i][2] = z_sum / pointRadiusSquaredDistance_right.size();
        }
    }//求取右轨桩点z

    for (int i = 0; i + 1 < right_train_stake.size(); i++)
    {
        vector<Vector3d> right_left_center;  //左轨-右轨-中心点
        Vector3d centerPoint;
        Vector3d rightPoint;
        Vector3d normal;
        normal[1] = -(left_train[i + 1][0] - left_train[i][0]);
        normal[0] = (left_train[i + 1][1] - left_train[i][1]);

        centerPoint[0] = (left_train_stake[i][0] + right_train_stake[i][0]) / 2;
        centerPoint[1] = (left_train_stake[i][1] + right_train_stake[i][1]) / 2;
        if (left_train_stake[i][2] <= right_train_stake[i][2])
        {
            centerPoint[2] = left_train_stake[i][2];
        }
        else
        {
            centerPoint[2] = right_train_stake[i][2];
        }

        mid_center_points.push_back(centerPoint);//保存中心点
        trainCenter.push_back(centerPoint);//中心点

        rightPoint[0] = left_train[i][0] + 1.5 * normal[0] / sqrt(normal[0] * normal[0] + normal[1] * normal[1]);
        rightPoint[1] = left_train[i][1] + 1.5 * normal[1] / sqrt(normal[0] * normal[0] + normal[1] * normal[1]);
        rightPoint[2] = left_train[i][2];
        right_left_center.push_back(left_train_stake[i]);
        right_left_center.push_back(right_train_stake[i]);
        right_left_center.push_back(centerPoint);

        if (trainCenterPt.size() == 0)
        {
            if (i % 100 == 0)
                trainCenterPt_sample.push_back(right_left_center);
        }
        if (trainCenterPt.size() > 0)
        {
            if (i > 0 && (i % 100 == 0))
                trainCenterPt_sample.push_back(right_left_center);
        }
        trainCenterPt.push_back(right_left_center);
    }

    left_train.clear();

    for (int i = 0; i < left_train.size() % 100; i++)
    {
        trainCenterPt.pop_back();
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr left_train_pcd_(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr right_train_pcd_(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr center_train_pcd_(new pcl::PointCloud<pcl::PointXYZ>);
    for (int i = 0; i < trainCenterPt_sample.size(); i++)
    {
        pcl::PointXYZ p;
        p.x = trainCenterPt_sample[i][0][0];
        p.y = trainCenterPt_sample[i][0][1];
        p.z = trainCenterPt_sample[i][0][2];
        left_train_pcd_->push_back(p);
        p.x = trainCenterPt_sample[i][1][0];
        p.y = trainCenterPt_sample[i][1][1];
        p.z = trainCenterPt_sample[i][1][2];
        right_train_pcd_->push_back(p);
        p.x = trainCenterPt_sample[i][2][0];
        p.y = trainCenterPt_sample[i][2][1];
        p.z = trainCenterPt_sample[i][2][2];
        center_train_pcd_->push_back(p);
    }
    renderWidget_->addPoints(left_train_pcd_, "left_train_points", 255, 0, 0, 10);
    renderWidget_->addPoints(right_train_pcd_, "right_train_points", 255, 0, 0, 10);
    renderWidget_->addPoints(center_train_pcd_, "center_train_points", 0, 255, 0, 10);

    vector<Vector3d> center;
    for (int i = 0; i + 1 < left_train.size(); i++)
    {
        Vector3d centerPoint;
        centerPoint[0] = (left_train_stake[i][0] + right_train_stake[i][0]) / 2;
        centerPoint[1] = (left_train_stake[i][1] + right_train_stake[i][1]) / 2;
        if (left_train_stake[i][2] > right_train_stake[i][2])
            centerPoint[2] = right_train_stake[i][2];
        else
            centerPoint[2] = left_train_stake[i][2];
        center.push_back(centerPoint);
    }
    showZRMSE = new Z_RMSE();
    double lzrmse = 0, rzrmse = 0, czrmse = 0;
    double lzsum = 0, rzsum = 0, czsum = 0;
    for (int i = 0; i + 1 < left_train.size(); i++)
    {
        lzsum += (left_train_stake[i][2] - left_train_stake[i + 1][2]) * (left_train_stake[i][2] - left_train_stake[i + 1][2]);
        rzsum += (right_train_stake[i][2] - right_train_stake[i + 1][2]) * (right_train_stake[i][2] - right_train_stake[i + 1][2]);
        czsum += (center[i][2] - center[i + 1][2]) * (center[i][2] - center[i + 1][2]);
    }

    int right_train_stake_pt_num = right_train_stake.size();
    lzrmse = sqrt(lzsum / (right_train_stake_pt_num - 1));
    rzrmse = sqrt(rzsum / (right_train_stake_pt_num - 1));
    czrmse = sqrt(czsum / (right_train_stake_pt_num - 1));
    connect(this, &trainStation_::emitZRMSE, showZRMSE, &Z_RMSE::getZRMSE);
    emitZRMSE(lzrmse, rzrmse, czrmse);
    showZRMSE->show();
    center.clear();

    /***********************************************************************************实**************************************************************************/
    QString desktop_path = QStandardPaths::writableLocation(QStandardPaths::DesktopLocation);//获取桌面路径
    QString folderPath = desktop_path + QDir::separator() + "TrainResults_Files" +
        QDir::separator() + "TrainProject_File_RealTime" + QDir::separator() + "TrainCenterPt_RealTime";
    QDir folderDir(folderPath);
    if (folderDir.exists()) {
        qDebug() << "文件夹已存在：" << folderPath;
        clearFolder1(folderPath);
        qDebug() << "文件夹内容已清空。";
    }
    else {
        // 创建文件夹
        if (folderDir.mkpath(folderPath)) {
            qDebug() << "文件夹创建成功：" << folderPath;
        }
        else {
            qWarning() << "无法创建文件夹：" << folderPath;
        }
    }

    QString excel_path_ = folderPath + "/" + "1" + ".txt";//设置文件路径、名、格式
    ofstream out_trainCenter;
    out_trainCenter.open(excel_path_.toStdString());
    for (int i = 0; i < trainCenterPt.size(); i++)
    {
        out_trainCenter << setw(20) << setiosflags(ios::fixed) << setprecision(4) << trainCenterPt[i][0][0] + mycloud.offset.x()
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << trainCenterPt[i][0][1] + mycloud.offset.y()
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << trainCenterPt[i][0][2] + mycloud.offset.z()
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << trainCenterPt[i][1][0] + mycloud.offset.x()
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << trainCenterPt[i][1][1] + mycloud.offset.y()
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << trainCenterPt[i][1][2] + mycloud.offset.z()
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << trainCenterPt[i][2][0] + mycloud.offset.x()
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << trainCenterPt[i][2][1] + mycloud.offset.y()
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << trainCenterPt[i][2][2] + mycloud.offset.z()
            << endl;
    }
    out_trainCenter.close();

    QString folderPath2 = desktop_path + QDir::separator() + "TrainResults_Files" +
        QDir::separator() + "TrainProject_File_RealTime" + QDir::separator() + "SampleTrainCenterPt_RealTime";
    QDir folderDir2(folderPath2);
    if (folderDir2.exists()) {
        qDebug() << "文件夹已存在：" << folderPath2;
        clearFolder1(folderPath2);
        qDebug() << "文件夹内容已清空。";
    }
    else {
        // 创建文件夹
        if (folderDir2.mkpath(folderPath2)) {
            qDebug() << "文件夹创建成功：" << folderPath2;
        }
        else {
            qWarning() << "无法创建文件夹：" << folderPath2;
        }
    }
    QString excel_path_2 = folderPath2 + "/" + "1" + ".txt";//设置文件路径、名、格式
    ofstream out_trainCenter2;
    out_trainCenter2.open(excel_path_2.toStdString());
    for (int i = 0; i < trainCenterPt_sample.size(); i++)
    {
        out_trainCenter2 << setw(20) << setiosflags(ios::fixed) << setprecision(4) << trainCenterPt_sample[i][0][0] + mycloud.offset.x()
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << trainCenterPt_sample[i][0][1] + mycloud.offset.y()
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << trainCenterPt_sample[i][0][2] + mycloud.offset.z()
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << trainCenterPt_sample[i][1][0] + mycloud.offset.x()
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << trainCenterPt_sample[i][1][1] + mycloud.offset.y()
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << trainCenterPt_sample[i][1][2] + mycloud.offset.z()
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << trainCenterPt_sample[i][2][0] + mycloud.offset.x()
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << trainCenterPt_sample[i][2][1] + mycloud.offset.y()
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << trainCenterPt_sample[i][2][2] + mycloud.offset.z()
            << endl;
    }
    out_trainCenter2.close();
    /*************************************************************************************************************************************************/

    points.clear();
    for (int i = 0; i < trainCenterPt_sample.size(); i++)
    {
        std::vector<std::vector<double>> l_r_c;
        for (int j = 0; j < trainCenterPt_sample[i].size(); j++)
        {
            std::vector<double> p;
            p.push_back(trainCenterPt_sample[i][j][0] + mycloud.offset.x());
            p.push_back(trainCenterPt_sample[i][j][1] + mycloud.offset.y());
            l_r_c.push_back(p);
            p.clear();
        }
        points.push_back(l_r_c);
        l_r_c.clear();
    }

    onCanceled();
}

void trainStation_::insertUndo()//修改为轨道采样点分割，输出为按y从小到大排序且带标签的点段
{
    /*if (insertOnce)
    {
        pcl::PointCloud<pcl::PointXYZ>::Ptr renderCloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::copyPointCloud(*samplePolylinePoints, *renderCloud);

        renderWidget_->removeShape("polyline_points");
        renderWidget_->addPoints(renderCloud, "polyline_points", 176, 255, 0, 6);

        pcl::copyPointCloud(*samplePolylinePoints, *pointsFORpolyline);
        insertOnce = false;
    }*/
   /* pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>);*/

    /*pcl::copyPointCloud(*mycloud.cloud, *pointsFORpolyline);*///记得注释

    /*pcl::copyPointCloud(*pointsFORpolyline_mid, *cloud_filtered);*/


    vector<Eigen::Vector3d> points;
    for (long i = 0; i < mid_center_points.size(); i++)
    {
        Eigen::Vector3d point;
        /*point[0] = cloud_filtered->at(i).x;
        point[1] = cloud_filtered->at(i).y;
        point[2] = cloud_filtered->at(i).z;*/
        point= mid_center_points[i];
        points.push_back(point);
    }

    sort(points.begin(), points.end(), compPointByY);

    qDebug() << "开始轨道中心点分割";

    QVector<QVector3D> point;
    QVector3D point_xyz;
    QVector3D point_rgb;
    point_xyz[0] = points[0][0];
    point_xyz[1] = points[0][1];
    point_xyz[2] = points[0][2];
    point_rgb[0] = 0;
    point_rgb[1] = 255;
    point_rgb[2] = 0;
    point.push_back(point_xyz);
    point.push_back(point_rgb);

    QVector<QVector<QVector3D>> data;
    data.push_back(point);

    double roads_length = 0;

    for (int i = 1; i < mid_center_points.size(); i++)//生成离散有序点链
    {
        point_xyz[0] = points[i][0];
        point_xyz[1] = points[i][1];
        point_xyz[2] = points[i][2];
        point_rgb[0] = 0;
        point_rgb[1] = 255;
        point_rgb[2] = 0;
       /* qDebug() << "x:" << points[i][0] << "  y:" << points[i][1] << "  z:" << points[i][2] << endl;*/
        point.push_back(point_xyz);
        point.push_back(point_rgb);
        data.push_back(point);

        point.clear();
    }

    qDebug() << "roads_length：" << roads_length << endl;

    roads_length = 0;
    for (int i = 1; i < data.size(); i++)
    {
        double set_length = sqrt((data[i][0][0] - data[i - 1][0][0]) * (data[i][0][0] - data[i - 1][0][0]) + (data[i][0][1] - data[i - 1][0][1]) * (data[i][0][1] - data[i - 1][0][1]));
        roads_length += set_length;
    }

    qDebug() << "roads_length：" << roads_length << endl;

    QVector<double> cur;
    int step = 100;
    int count1 = 0;
    int count2 = 0;
    int count3 = 0;
    vector<double> vector_1;
    vector<double> vector_2;
    vector<int> flags_;
    for (long i = 0; i < data.size(); i++)
    {
        flags_.push_back(0);
    }

    int count = 0;

    QVector<QVector<QVector3D>> line;
    QVector<QVector<QVector3D>> arc;
    QVector<QVector<QVector3D>> spiral;

    for (int i = step; i < data.size() - step; i++)
    {
        float dx1 = data[i][0][0] - data[i - step][0][0];
        float dy1 = data[i][0][1] - data[i - step][0][1];
        float dx2 = data[i + step][0][0] - data[i][0][0];
        float dy2 = data[i + step][0][1] - data[i][0][1];
        double k1 = dx1 / (dy1 + 0.0000000001);
        double k2 = dx2 / (dy2 + 0.0000000001);
        double am1 = atan(k1);
        double am2 = atan(k2);
        double len = sqrt(dx1 * dx1 + dy1 * dy1) + sqrt(dx2 * dx2 + dy2 * dy2);
        double c = abs(am2 - am1) / len;
        count++;
        vector_1.push_back(count);
        vector_2.push_back(c);
        /*qDebug() << "am1:" << am1 << "am2:" << am2<<"abs(am2 - am1):"<< abs(am2 - am1);*/
        
        if (c > 0.00055 && c < 0.00065)
        {
            data[i /*- step*/][1][0] = 255;
            data[i /*- step*/][1][1] = 0;
            data[i /*- step*/][1][2] = 0;
            flags_[i /*- step*/] = 2;//圆弧点
            count1++;
            arc.push_back(data[i /*- step*/]);
        }

        if (c < 0.00010)
        {
            data[i /*- step*/][1][0] = 255;
            data[i /*- step*/][1][1] = 255;
            data[i /*- step*/][1][2] = 0;
            flags_[i /*- step*/] = 1;//直线点
            count2++;
            line.push_back(data[i /*- step*/]);
        }

        if (c > 0.00010 && c < 00.00055 || c>0.00065)
        {
            spiral.push_back(data[i /*- step*/]);
            flags_[i /*- step*/] = 3;;
        }
    
        cur.push_back(c);

       
    }

    //pcl::visualization::PCLPlotter* plot_line1(new visualization::PCLPlotter);
    //plot_line1->addPlotData(vector_1, vector_2, "display", vtkChart::POINTS);//X,Y均为double型的向量
    //plot_line1->setShowLegend(false);
    //plot_line1->plot();

    vector<Eigen::Vector3d> points_segment;    //生成点链段，作为拟合的输入
    points_segment.push_back(points[0]);
    for (long i = 1; i < mid_center_points.size(); i++)
    {
        if (flags_[i] != 0)
        {
            qDebug() << "flag[i]:" << flags_[i] << endl;
            if (flags_[i] != flags_[i - 1] && points_segment.size() > 30)
            {
                points_segments.push_back(points_segment);
                points_segment.clear();
            }
            points_segment.push_back(points[i]);
        }
    }
    points_segments.push_back(points_segment);
    qDebug() << "points_segments.size():" << points_segments.size() << endl;

    /*for (int i = 0; i < points_segments.size(); i++)
    {
        qDebug() << "points_segments[" << i << "]:" << points_segments[i][0][0] << "  " << points_segments[i][0][1] << endl;
        qDebug() << "points_segments[" << i << "]:" << points_segments[i][points_segments[i].size()-1][0] << "  " << points_segments[i][points_segments[i].size() - 1][1] << endl;
    }*/

    pcl::PointCloud<PointT>::Ptr clouds_track_line(new pcl::PointCloud<PointT>);
    clouds_track_line->width = line.size();
    clouds_track_line->height = 1;
    clouds_track_line->resize(line.size());
    for (long j = 0; j < line.size(); j++)
    {
        clouds_track_line->points[j].x = line[j][0][0];
        clouds_track_line->points[j].y = line[j][0][1];
        clouds_track_line->points[j].z = line[j][0][2];
    }
    //std::string filename_track_line = "E:\\Rail_BIM_Model_Construction\\result\\test_segment_line_1.pcd";
    //pcl::io::savePCDFileASCII(filename_track_line, *clouds_track_line);

    pcl::PointCloud<PointT>::Ptr clouds_track_arc(new pcl::PointCloud<PointT>);
    clouds_track_arc->width = arc.size();
    clouds_track_arc->height = 1;
    clouds_track_arc->resize(arc.size());
    for (long j = 0; j < arc.size(); j++)
    {
        clouds_track_arc->points[j].x = arc[j][0][0];
        clouds_track_arc->points[j].y = arc[j][0][1];
        clouds_track_arc->points[j].z = arc[j][0][2];
    }
   // std::string filename_track_arc = "E:\\Rail_BIM_Model_Construction\\result\\test_segment_arc_1.pcd";
   // pcl::io::savePCDFileASCII(filename_track_arc, *clouds_track_arc);

    pcl::PointCloud<PointT>::Ptr clouds_track_spiral(new pcl::PointCloud<PointT>);
    clouds_track_spiral->width = spiral.size();
    clouds_track_spiral->height = 1;
    clouds_track_spiral->resize(spiral.size());
    for (long j = 0; j < spiral.size(); j++)
    {
        clouds_track_spiral->points[j].x = spiral[j][0][0];
        clouds_track_spiral->points[j].y = spiral[j][0][1];
        clouds_track_spiral->points[j].z = spiral[j][0][2];
    }
    //std::string filename_track_spiral = "E:\\Rail_BIM_Model_Construction\\result\\test_segment_spiral_1.pcd";
    //pcl::io::savePCDFileASCII(filename_track_spiral, *clouds_track_spiral);


    pcl::PointCloud<pcl::PointXYZ>::Ptr renderCloud_line(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::copyPointCloud(*clouds_track_line, *renderCloud_line);
    renderWidget_->addPoints(renderCloud_line, "polyline_points_1", 0, 0, 255, 6);//纯蓝直线


    pcl::PointCloud<pcl::PointXYZ>::Ptr renderCloud_arc(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::copyPointCloud(*clouds_track_arc, *renderCloud_arc);
    renderWidget_->addPoints(renderCloud_arc, "polyline_points_2", 128, 0, 128, 6);//紫色圆弧


    pcl::PointCloud<pcl::PointXYZ>::Ptr renderCloud_spiral(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::copyPointCloud(*clouds_track_spiral, *renderCloud_spiral);
    renderWidget_->addPoints(renderCloud_spiral, "polyline_points_3", 255, 0, 255, 6);//洋红缓和曲线
}

void trainStation_::showCurve()
{
    //输入为按y从小到大排序且带标签的点段
    Solvepara solvepara;
    Vector3d mean_coor;
	vector<vector<double> > u_init, u_medi, u_rst;
	vector<Vector3d> start_points;
    int segment_number = points_segments.size();
    cout << "segment_number:" << segment_number << endl;
	//首先对u和para初始化
    for (int i = 0; i < segment_number; i++)
    {
        start_points.push_back(points_segments[i][0]);
        vector<double> u_init_i;
        u_init_i.push_back(0);
        double dis_sum_i = 0;
        for (int j = 1; j < points_segments[i].size(); j++)
        {
            double dis = sqrt((points_segments[i][j][0] - points_segments[i][j - 1][0]) * (points_segments[i][j][0] - points_segments[i][j - 1][0]) + (points_segments[i][j][1] - points_segments[i][j - 1][1]) * (points_segments[i][j][1] - points_segments[i][j - 1][1]));
            dis_sum_i += dis;
            u_init_i.push_back(dis_sum_i);
        }
        u_init.push_back(u_init_i);
    }
    cout << "segment_number:" << segment_number << endl;
	ofstream ofs_src("xyz_src.txt");
	ofs_src.precision(12);
	for (int i = 0; i < segment_number; i++)
	{
		for (int j = 0; j < points_segments[i].size(); j++)
		{
			ofs_src << "x:" << points_segments[i][j][0] << "   " << "y:" << points_segments[i][j][1] << endl;
		}
	}
	ofs_src.close();
    cout << "segment_number:" << segment_number << endl;

	// 曲线参数迭代初值
	vector<Vector3d> greek_init(segment_number), greek_medi, greek_rst;
	vector<Vector2d> greek_v_init(segment_number), greek_v_medi, greek_v_rst;

	clock_t start, end;
	start = clock();

	u_medi = u_init; greek_medi = greek_init; greek_v_medi = greek_v_init;
    vector<double> output_rmse;
	for (int major_iter = 0; major_iter < 2; major_iter++)
	{
		solvepara.panel_.major_iter_num = major_iter + 1; // 告诉优化器这是第几次循环
		solvepara.solveParaByFixedU(u_medi, greek_medi, greek_v_medi, points_segments, greek_rst, greek_v_rst);
		greek_medi = greek_rst; greek_v_medi = greek_v_rst;
		solvepara.solveUByFixedPara(u_medi, greek_medi, greek_v_medi, points_segments, u_rst, output_rmse);
		u_medi = u_rst;
	}

	end = clock();
	cout << endl << "Total time:" << (double)(end - start) / CLOCKS_PER_SEC << "s" << endl; //s为单位

	//// 高程方向优化
	////vector<double> global_u = solvepara.translateUtoGlobal(u_medi);
	////vector<vector<double> > Vu_init; vector<vector<Vector3d> > Vpoints_segmented; vector<Vector3d> Vstart_points;
	////solvepara.segmentPointsByKnownU(30.0, total_points, global_u, Vpoints_segmented, Vu_init, Vstart_points);
	////vector<double> Zstart = solvepara.ZsolveParaByFixedU(Vu_init, Vpoints_segmented, greek_v_rst);
	////vector<double> base_u = solvepara.ccltGlobalBaseU(u_medi);  //水平线形u转换
	////vector<double> base_v = solvepara.ccltGlobalBaseU(Vu_init); //垂直线形转换
    vector<Vector3d> points;
    vector<vector<Vector3d>> seg_points;
	Display display;
	const string output_shape = "curve_vec_100.shp";
	display.generateShapeByGreek(output_shape, u_medi, greek_medi, greek_v_rst, start_points, mean_coor,points, seg_points);

	//display.ZgenerateShapeByGreek(output_shape, u_medi, greek_medi, greek_v_rst, start_points, mean_coor, Zstart, base_u, base_v);
	/*vector<ZPara> zpara = solvepara.optimizeHeight(points_segmented, u_medi);
	display.ZgenerateShapeByZPara(output_shape, u_medi, greek_medi, greek_v_rst, start_points, mean_coor, zpara, points_segmented);*/

	std::cout << endl << "process complete" << endl;

	////ofstream ofs("u.txt");
	////for (int i = 0; i < u_medi.size(); i++)
	////{
	////	for (int j = 0; j < u_medi[i].size(); j++)
	////	{
	////		ofs << i << "," << j << "," << u_medi[i][j] << endl;
	////	}
	////}



	//// 创建车道曲线对象
	//QColor actorColor = Qt::cyan;
	//pcl::PointCloud<pcl::PointXYZ>::Ptr renderPoint(new pcl::PointCloud<pcl::PointXYZ>);
	//pcl::copyPointCloud(*pointsFORpolyline, *renderPoint);
	//midLineActor = make_pair(renderPoint, actorColor);

	//// 移除车道线点，显示成车道曲线
	//renderWidget_->removeShape("polyline_points");

	//int curIndex = (int)lineActor_vec.size() + 1;
	//QString polylineName = "lane line " + QString::number(curIndex);

	//// 移除车道线渲染对象
	//renderWidget_->removeShape(polylineName);

	//renderWidget_->addLinesStrip(renderPoint, polylineName, actorColor.red(), actorColor.green(), actorColor.blue(), 3);
}

void trainStation_::showOhterCurve()
{
    // 创建车道曲线对象
    QColor actorColor = Qt::cyan;
    pcl::PointCloud<pcl::PointXYZ>::Ptr renderPoint(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::copyPointCloud(*pointsFORpolyline2, *renderPoint);
    midLineActor = make_pair(renderPoint, actorColor);

    // 移除车道线点，显示成车道曲线
    //renderWidget_->removeShape("polyline_points");

    int curIndex = (int)lineActor_vec.size() + 1;
    QString polylineName = "lane line other " + QString::number(curIndex);

    // 移除车道线渲染对象
    renderWidget_->removeShape(polylineName);

    renderWidget_->addLinesStrip(renderPoint, polylineName, actorColor.red(), actorColor.green(), actorColor.blue(), 3);
    
}
void trainStation_::showMidlineCurve()
{
    // 创建车道曲线对象
    QColor actorColor = Qt::cyan;
    pcl::PointCloud<pcl::PointXYZ>::Ptr renderPoint(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::copyPointCloud(*pointsFORpolyline_mid, *renderPoint);
    midLineActor = make_pair(renderPoint, actorColor);

    // 移除车道线点，显示成车道曲线
    //renderWidget_->removeShape("polyline_points");

    int curIndex = (int)lineActor_vec.size() + 1;
    QString polylineName = "lane mid Line " + QString::number(curIndex);

    // 移除车道线渲染对象
    renderWidget_->removeShape(polylineName);

    renderWidget_->addLinesStrip(renderPoint, polylineName, actorColor.red(), actorColor.green(), actorColor.blue(), 3);
}

void trainStation_::changeMidlineColor()
{
	QColor color = QColorDialog::getColor(Qt::white, this, tr("Select color for lane line"));
	int curIndex = (int)lineActor_vec.size() + 1;
	if (color.isValid() && midLineActor.first->size() > 0)
	{
		QString polylineName = "lane line " + QString::number(curIndex);
		//先移除当前显示的车道线
		renderWidget_->removeShape(polylineName);
		//更改车道线的颜色并添加显示
		midLineActor.second = color;
		renderWidget_->addLinesStrip(midLineActor.first, polylineName, color.red(), color.green(), color.blue(), 3);
	}
}

void trainStation_::generateCurveDone()
{
	if (midLineActor.first->size() == 0)
		return;

#pragma omp parallel for
	for (int i = 0; i < pointsFORpolyline->points.size(); ++i)
	{
		pointsFORpolyline->points[i].r = midLineActor.second.red();
		pointsFORpolyline->points[i].g = midLineActor.second.green();
		pointsFORpolyline->points[i].b = midLineActor.second.blue();
	}

	pointLine_.emplace_back(*pointsFORpolyline);

	//将临时的车道线对象添加到车道线容器中，清除临时车道线对象
	lineActor_vec.emplace_back(midLineActor);
	midLineActor.first.reset(new pcl::PointCloud<pcl::PointXYZ>);
	//viewerPtr->getRenderWindow()->GetRenderers()->GetFirstRenderer()->RemoveActor(midLineActor.first);
	//viewerPtr->getRenderWindow()->GetRenderers()->GetFirstRenderer()->AddActor(lineActor_vec.back().first);

	//先添加Item才能修改
	int iCount = ui->comboBox->count();         //获取总Item数
    QString midLineActorName = tr("lane line ") + QString::number(iCount + 1);
	ui->comboBox->addItem(midLineActorName);                  //先添加一个Item，内容为轨道线名称，在paintEvent中绘制颜色图标

	ui->conformBtn_3->setEnabled(false);
	//ui->goNextBtn->setEnabled(true);
}


void trainStation_::generateCurveDone_elect()
{
    if (midLineActor.first->size() == 0)
        return;

#pragma omp parallel for
    for (int i = 0; i < pointsFORpolyline->points.size(); ++i)
    {
        pointsFORpolyline->points[i].r = midLineActor.second.red();
        pointsFORpolyline->points[i].g = midLineActor.second.green();
        pointsFORpolyline->points[i].b = midLineActor.second.blue();
    }

    pointLine_.emplace_back(*pointsFORpolyline);

    //将临时的车道线对象添加到车道线容器中，清除临时车道线对象
    lineActor_vec.emplace_back(midLineActor);
    midLineActor.first.reset(new pcl::PointCloud<pcl::PointXYZ>);
    //viewerPtr->getRenderWindow()->GetRenderers()->GetFirstRenderer()->RemoveActor(midLineActor.first);
    //viewerPtr->getRenderWindow()->GetRenderers()->GetFirstRenderer()->AddActor(lineActor_vec.back().first);

    //先添加Item才能修改
    int iCount = ui->comboBox_2->count();         //获取总Item数
    QString midLineActorName = tr("electric line ") + QString::number(iCount + 1);
    ui->comboBox_2->addItem(midLineActorName);                  //先添加一个Item，内容为轨道线名称，在paintEvent中绘制颜色图标

    ui->conformBtn_33->setEnabled(false);
    ui->goNextBtn2->setEnabled(true);
}




void trainStation_::selectToNextLine()
{
	ui->conformBtn_3->setEnabled(true);
	//ui->goNextBtn->setEnabled(false);
    ui->conformBtn_33->setEnabled(true);
    ui->goNextBtn2->setEnabled(false);
	pointsFORpolyline.reset(new PointCloudT);
    seedPointClouds.resize(0);
    seedPointClouds.clear();
	insertOnce = false;

	midLineActor.first.reset(new pcl::PointCloud<pcl::PointXYZ>);
    
	seedPoint.x = NAN, seedPoint.y = NAN, seedPoint.z = NAN;
    xmid = NAN, ymid = NAN;
	fixPoint_single_line.x = 0, fixPoint_single_line.y = 0, fixPoint_single_line.z = 0;

}

void trainStation_::saveSingleLine()
{
	if (ui->comboBox->count() == 0)
		return;

	int lineIndex = ui->comboBox->currentIndex();
	PointCloudT tempCloud = pointLine_[lineIndex];

	QString saveFilePath = QFileDialog::getSaveFileName(this, tr("Save shapefile"), "", ".shp");
	if (saveFilePath.isEmpty()) return;

	FileIO fileIO;
	if (!fileIO.saveShpLine(saveFilePath, tempCloud))
	{
		return;
	}

	if (ui->checkBox->isChecked())
		emit singleLineSaved(lineIndex);
}
void trainStation_::saveSingleLine_elect()
{
    if (ui->comboBox_2->count() == 0)
        return;

    int lineIndex = ui->comboBox_2->currentIndex();
    PointCloudT tempCloud = pointLine_[lineIndex];

    QString saveFilePath = QFileDialog::getSaveFileName(this, tr("Save shapefile"), "", ".shp");
    if (saveFilePath.isEmpty()) return;

    FileIO fileIO;
    if (!fileIO.saveShpLine(saveFilePath, tempCloud))
    {
        return;
    }

    if (ui->checkBox_3->isChecked())
        emit singleLineSaved(lineIndex);
}


void trainStation_::saveMutiLine()
{
	QString saveFilePath = QFileDialog::getSaveFileName(this, tr("Save shapefile"), "", ".shp");
	if (saveFilePath.isEmpty()) return;

	QFileInfo fileInfo(saveFilePath);
	std::string fileName = MyTool::fromQString(fileInfo.baseName());

	const char* driver_name = "ESRI Shapefile";
	GDALDriver* driver;
	OGRRegisterAll();

	driver = GetGDALDriverManager()->GetDriverByName(driver_name);
	if (driver == nullptr) {
		cout << driver_name << " driver is not available";
		return;
	}

	GDALDataset* dataset = driver->Create(saveFilePath.toStdString().c_str(), 0, 0, 0, GDT_Unknown, nullptr);
	if (dataset == nullptr) {
		cout << "Create shapefile failed";
		return;
	}

	OGRLayer* layer;
	layer = dataset->CreateLayer(fileName.c_str(), nullptr, wkbLineString, nullptr);
	if (layer == nullptr) {
		cout << "Create layer failed";
		GDALClose(dataset);
		return;
	}
	//下面创建属性表
	OGRFieldDefn field_name("Mid line", OFTString); //创建Name字段MID即模型名
	field_name.SetWidth(32);
	layer->CreateField(&field_name);
	int idx = 1;
	for (const auto& ring : pointLine_) {
		std::string name = "midLine_" + std::to_string(idx);

		OGRLineString pLine;

		for (auto p : ring) {
			OGRPoint pt;

			pt.setX(p.x);
			pt.setY(p.y);
			pt.setZ(p.z);

			pLine.addPoint(&pt);
		}

		OGRFeature* poFeature = OGRFeature::CreateFeature(layer->GetLayerDefn());
		poFeature->SetField(0, name.c_str());
		poFeature->SetGeometry(&pLine);
		if (layer->CreateFeature(poFeature) != OGRERR_NONE) {
			cout << "Failed to create feature in shapefile";
			GDALClose(dataset);
			return;
		}
		OGRFeature::DestroyFeature(poFeature);
		idx++;
	}
	GDALClose(dataset);

	if (ui->checkBox->isChecked())
		emit multiLineSaved(pointLine_.size());
}

void trainStation_::callBack_seedPointSelect(Eigen::Vector3f& worldPoint)
{
	pcl::PointXYZ using_point;
	using_point.x = worldPoint[0];
	using_point.y = worldPoint[1];
	using_point.z = worldPoint[2];

	pcl::PointCloud<pcl::PointXYZ>::Ptr selectPoint(new pcl::PointCloud<pcl::PointXYZ>);
	selectPoint->points.push_back(using_point);

	// Draw clicked points in red:
	renderWidget_->removeShape("clicked_points");
	renderWidget_->addPoints(selectPoint, "clicked_points", 255, 85, 255, 14);

	seedPoint.x = using_point.x;
	seedPoint.y = using_point.y;
	seedPoint.z = using_point.z;

    seed_points.push_back(seedPoint);
	/*seedPointClouds.points.emplace_back(seedPoint);*/
	if (seedPointClouds.points.size() == 2)
	{
		this->disconnect(viewerEvent_callback);
		renderWidget_->toolManager->changeTool(CameraTool);
	}
}

inline double dis(Vector3d lp1, Vector3d lp2, Vector3d p)//计算点到直线的垂直距离(2维)
{
    double dis = 0;
    Vector3d line = lp2 - lp1;
    Vector3d pToline = p - lp1;
    double cross = -pToline[0] * line[1] + pToline[1] * line[0];
    dis = cross / sqrt(line[0] * line[0] + line[1] * line[1]);
    return dis;
}

void trainStation_::callBack_seedFeaturePoints(Eigen::Vector3f& worldPoint)//选择定里程的特征点
{
    connect(renderWidget_->toolCamera.get(), &ToolCamera::posChanged, this, &trainStation_::update_label_pos, Qt::UniqueConnection);

	pcl::PointXYZ using_point1;
	using_point1.x = worldPoint[0];
	using_point1.y = worldPoint[1];
	using_point1.z = worldPoint[2];

    pcl::PointCloud<pcl::PointXYZ>::Ptr selectPoint(new pcl::PointCloud<pcl::PointXYZ>);
    selectPoint->points.push_back(using_point1);
    renderWidget_->removeShape("clicked_points");
    renderWidget_->addPoints(selectPoint, "clicked_points", 255, 85, 255, 10);

    Vector3d p;
    p[0] = using_point1.x;
    p[1] = using_point1.y;
    p[2] = using_point1.z;
    dis_feature_points.push_back(p);

	pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);

	cloud->points.resize(cloud_c.size());

	for (int i = 0; i < cloud_c.size(); i++)
	{
		cloud->points[i].x = cloud_c.points[i].x;
		cloud->points[i].y = cloud_c.points[i].y;
		cloud->points[i].z = cloud_c.points[i].z;
	}

	pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
	std::vector<int> ptIdxByKNN(1);      //存储查询点近邻索引
	std::vector<float> ptKNN(1); 		 //存储近邻点对应距离平方
	kdtree.setInputCloud(cloud);//设置搜索空间

    if (ui->radioButton->isChecked() && dis_feature_points.size() == 1)
    {
        ptIdxByKNN.clear();
        ptKNN.clear();
        //Eigen::Vector3f worldPoint = renderWidget_->camera->convert_2dTo3dPlane2(Point);
        pcl::PointXYZ using_point;
        using_point.x = dis_feature_points[0][0];
        using_point.y = dis_feature_points[0][1];
        using_point.z = dis_feature_points[0][2];

        int n = kdtree.nearestKSearch(using_point, 1, ptIdxByKNN, ptKNN);

        pcl::PointCloud<pcl::PointXYZ>::Ptr line_points(new pcl::PointCloud<pcl::PointXYZ>);
        line_points->push_back(using_point);
        line_points->push_back(cloud->points[ptIdxByKNN[0]]);
       
        renderWidget_->addLines(line_points, "1", 255, 0, 0, 10);

        referenceCenterPt[0] = cloud_c.points[ptIdxByKNN[0]].x;
        referenceCenterPt[1] = cloud_c.points[ptIdxByKNN[0]].y;
        referenceCenterPt[2] = 0;

        bool ok;
        QString text = QInputDialog::getText(this, tr("里程设置"), tr("请输入参考里程："), QLineEdit::Normal, QString::number(0), &ok);
        if (ok)
        {
            referenceCenterID = int(text.toDouble()) / 1000;
            centerPtStartDistance = fmod(text.toDouble(), 1000);
            generate_stakeID_2(text.toDouble());//生成参考桩号
            QMessageBox::information(NULL, "", "里程设置完成！");
            renderWidget_->removeShape("1");
            renderWidget_->removeShape("clicked_points");
            dis_feature_points.clear();

            ptIdxByKNN.clear();
            ptKNN.clear();
        }
        else
        {
            renderWidget_->removeShape("1");
            renderWidget_->removeShape("clicked_points");
            dis_feature_points.clear();

            ptIdxByKNN.clear();
            ptKNN.clear();
            return;
        }
    }
	if(ui->radioButton_2->isChecked() && dis_feature_points.size() == 2)
	{
		ptIdxByKNN.clear();
		ptKNN.clear();
		pcl::PointXYZ p1, p2;
		p1.x = dis_feature_points[0][0];
		p1.y = dis_feature_points[0][1];
		p1.z = dis_feature_points[0][2];
		p2.x = dis_feature_points[1][0];
		p2.y = dis_feature_points[1][1];
		p2.z = dis_feature_points[1][2];

        
		pcl::PointCloud<pcl::PointXYZ>::Ptr line_points_hori(new pcl::PointCloud<pcl::PointXYZ>);
		line_points_hori->push_back(p1);
		line_points_hori->push_back(p2);
		renderWidget_->addLines(line_points_hori, "1", 255, 0, 0, 10);
		//Eigen::Vector3f worldPoint = renderWidget_->camera->convert_2dTo3dPlane2(Point);
		pcl::PointXYZ using_point;
		using_point.x = (p1.x + p2.x) / 2;
		using_point.y = (p1.y + p2.y) / 2;
		using_point.z = (p1.z + p2.z) / 2;

		int n = kdtree.nearestKSearch(using_point, 1, ptIdxByKNN, ptKNN);

		pcl::PointCloud<pcl::PointXYZ>::Ptr line_points_v(new pcl::PointCloud<pcl::PointXYZ>);
		line_points_v->push_back(using_point);
		line_points_v->push_back(cloud->points[ptIdxByKNN[0]]);
		renderWidget_->addLines(line_points_v, "2", 255, 0, 0, 10);

		referenceCenterPt[0] = cloud_c.points[ptIdxByKNN[0]].x;
		referenceCenterPt[1] = cloud_c.points[ptIdxByKNN[0]].y;
		referenceCenterPt[2] = 0;
		 bool ok;
        QString text = QInputDialog::getText(this, tr("参考里程输入"), tr("请输入参考里程："), QLineEdit::Normal, QString::number(0), &ok);
        if (ok)
        {
            referenceCenterID = int(text.toDouble()) / 1000;
            centerPtStartDistance = fmod(text.toDouble(), 1000);
            generate_stakeID_2(text.toDouble());//生成参考桩号
            QMessageBox::information(NULL, "", "里程设置完成！");
            renderWidget_->removeShape("1");
            renderWidget_->removeShape("2");
            renderWidget_->removeShape("clicked_points");
            dis_feature_points.clear();

            ptIdxByKNN.clear();
            ptKNN.clear();
        }
        else
        {
            renderWidget_->removeShape("1");
            renderWidget_->removeShape("2");
            renderWidget_->removeShape("clicked_points");
            dis_feature_points.clear();

            ptIdxByKNN.clear();
            ptKNN.clear();
            return;
        }
	}
    if (ui->radioButton_3->isChecked() && dis_feature_points.size() == 4)
    {
        ptIdxByKNN.clear();
        ptKNN.clear();
        pcl::PointXYZ p1, p2, p3, p4,p_left_mid, p_right_mid,cross;
        p1.x = dis_feature_points[0][0];
        p1.y = dis_feature_points[0][1];
        p1.z = dis_feature_points[0][2];
        p2.x = dis_feature_points[1][0];
        p2.y = dis_feature_points[1][1];
        p2.z = dis_feature_points[1][2];
        p3.x = dis_feature_points[2][0];
        p3.y = dis_feature_points[2][1];
        p3.z = dis_feature_points[2][2];
        p4.x = dis_feature_points[3][0];
        p4.y = dis_feature_points[3][1];
        p4.z = dis_feature_points[3][2];
        p_left_mid.x = (p1.x + p2.x) / 2;
        p_left_mid.y = (p1.y + p2.y) / 2;
        p_left_mid.z = (p1.z + p2.z) / 2;
        p_right_mid.x = (p3.x + p4.x) / 2;
        p_right_mid.y = (p3.y + p4.y) / 2;
        p_right_mid.z = (p3.z + p4.z) / 2;

       
        pcl::PointCloud<pcl::PointXYZ>::Ptr line_points_left(new pcl::PointCloud<pcl::PointXYZ>);
        line_points_left->push_back(p1);
        line_points_left->push_back(p2);
        renderWidget_->addLines(line_points_left, "1", 255, 0, 0, 10);
        pcl::PointCloud<pcl::PointXYZ>::Ptr line_points_right(new pcl::PointCloud<pcl::PointXYZ>);
        line_points_right->push_back(p3);
        line_points_right->push_back(p4);
        renderWidget_->addLines(line_points_right, "2", 255, 0, 0, 10);
        pcl::PointCloud<pcl::PointXYZ>::Ptr line_points_mid(new pcl::PointCloud<pcl::PointXYZ>);
        line_points_mid->push_back(p_left_mid);
        line_points_mid->push_back(p_right_mid);
        renderWidget_->addLines(line_points_mid, "3", 255, 0, 0, 10);

        Vector3d lp1, lp2, cloud_p;
        lp1[0] = p_left_mid.x;
        lp1[1] = p_left_mid.y;
        lp1[2] = p_left_mid.z;
        lp2[0] = p_right_mid.x;
        lp2[1] = p_right_mid.y;
        lp2[2] = p_right_mid.z;
        double mindis = 100000000, pToLineDis=0;
        int flag_min_dis = 0;
       
        for (int i = 0; i < cloud_c.size(); i++)
        {
            cloud_p[0] = cloud_c.points[i].x;
            cloud_p[1] = cloud_c.points[i].y;
            cloud_p[2] = cloud_c.points[i].z;
            pToLineDis = abs(dis(lp1, lp2, cloud_p));
            if (pToLineDis < mindis)
            {
                mindis = pToLineDis;
                flag_min_dis = i;
            }
        }
       
        cross.x = cloud_c.points[flag_min_dis].x;
        cross.y = cloud_c.points[flag_min_dis].y;
        cross.z = cloud_c.points[flag_min_dis].z;
        pcl::PointCloud<pcl::PointXYZ>::Ptr cross_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        cross_cloud->push_back(cross);
        renderWidget_->addPoints(cross_cloud, "4", 255, 0, 0, 10);

        referenceCenterPt[0] = cloud_c.points[flag_min_dis].x;
        referenceCenterPt[1] = cloud_c.points[flag_min_dis].y;
        referenceCenterPt[2] = 0;
        bool ok;
        QString text = QInputDialog::getText(this, tr("参考里程输入"), tr("请输入参考里程："), QLineEdit::Normal, QString::number(0), &ok);
        if (ok)
        {
            referenceCenterID = int(text.toDouble()) / 1000;
            centerPtStartDistance = fmod(text.toDouble(), 1000);
            generate_stakeID_2(text.toDouble());//生成参考桩号
            QMessageBox::information(NULL, "", "里程设置完成！");
            renderWidget_->removeShape("1");
            renderWidget_->removeShape("2");
            renderWidget_->removeShape("3");
            renderWidget_->removeShape("4");
            renderWidget_->removeShape("clicked_points");
            dis_feature_points.clear();

            ptIdxByKNN.clear();
            ptKNN.clear();
        }
        else
        {
            renderWidget_->removeShape("1");
            renderWidget_->removeShape("2");
            renderWidget_->removeShape("3");
            renderWidget_->removeShape("4");
            renderWidget_->removeShape("clicked_points");
            dis_feature_points.clear();

            ptIdxByKNN.clear();
            ptKNN.clear();
            return;
        }
    }
    if (ui->radioButton_4->isChecked() && dis_feature_points.size() == 2)
    {
        ptIdxByKNN.clear();
        ptKNN.clear();
        
        int flag_start = 0, flag_end = 0, flag_mid = 0;
        pcl::PointXYZ using_point;
        using_point.x = dis_feature_points[0][0];
        using_point.y = dis_feature_points[0][1];
        using_point.z = dis_feature_points[0][2];
        kdtree.nearestKSearch(using_point, 1, ptIdxByKNN, ptKNN);
        flag_start = ptIdxByKNN[0];

        pcl::PointCloud<pcl::PointXYZ>::Ptr line_points1(new pcl::PointCloud<pcl::PointXYZ>);
        line_points1->push_back(using_point);
        line_points1->push_back(cloud->points[flag_start]);
        renderWidget_->addLines(line_points1, "1", 255, 0, 0, 10);

        ptIdxByKNN.clear();
        ptKNN.clear();

        using_point.x = dis_feature_points[1][0];
        using_point.y = dis_feature_points[1][1];
        using_point.z = dis_feature_points[1][2];
        kdtree.nearestKSearch(using_point, 1, ptIdxByKNN, ptKNN);
        flag_end = ptIdxByKNN[0];

        flag_mid = int((flag_start + flag_end) / 2);

        pcl::PointCloud<pcl::PointXYZ>::Ptr line_points2(new pcl::PointCloud<pcl::PointXYZ>);
        line_points2->push_back(using_point);
        line_points2->push_back(cloud->points[flag_end]);
        renderWidget_->addLines(line_points2, "2", 255, 0, 0, 10);

        pcl::PointXYZ midPt;
        midPt.x = cloud_c.points[flag_mid].x;
        midPt.y = cloud_c.points[flag_mid].y;
        midPt.z = cloud_c.points[flag_mid].z;
        pcl::PointCloud<pcl::PointXYZ>::Ptr mid_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        mid_cloud->push_back(midPt);
        renderWidget_->addPoints(mid_cloud, "3", 255, 0, 0, 10);

        referenceCenterPt[0] = cloud_c.points[flag_mid].x;
        referenceCenterPt[1] = cloud_c.points[flag_mid].y;
        referenceCenterPt[2] = 0;

        bool ok;
        QString text = QInputDialog::getText(this, tr("里程设置"), tr("请输入参考里程："), QLineEdit::Normal, QString::number(0), &ok);
        if (ok)
        {
            referenceCenterID = int(text.toDouble()) / 1000;
            centerPtStartDistance = fmod(text.toDouble(), 1000);
            generate_stakeID_2(text.toDouble());//生成参考桩号
            QMessageBox::information(NULL, "", "里程设置完成！");
            renderWidget_->removeShape("1");
            renderWidget_->removeShape("2");
            renderWidget_->removeShape("3");
            renderWidget_->removeShape("clicked_points");
            dis_feature_points.clear();

            ptIdxByKNN.clear();
            ptKNN.clear();
        }
        else
        {
            renderWidget_->removeShape("1");
            renderWidget_->removeShape("2");
            renderWidget_->removeShape("3");
            renderWidget_->removeShape("clicked_points");
            dis_feature_points.clear();

            ptIdxByKNN.clear();
            ptKNN.clear();
            return;
        }
    }

    stakeID_distance_first_dis = stakeID_distance_2;
}

void trainStation_::callBack_addSamplePoint(Eigen::Vector3f& worldPoint)
{
	PointT using_point;
	using_point.x = worldPoint[0];
	using_point.y = worldPoint[1];
	using_point.z = worldPoint[2];

	pcl::PointCloud<pcl::PointXYZ>::Ptr selectPoint(new pcl::PointCloud<pcl::PointXYZ>);
	selectPoint->points.push_back(pcl::PointXYZ(using_point.x, using_point.y, using_point.z));
	// 当前点击的点标记为粉色
	renderWidget_->removeShape("clicked_points");
	renderWidget_->addPoints(selectPoint, "clicked_points", 255, 85, 255, 10);
	// 渲染所有车道线点
	renderWidget_->removeShape("polyline_points");
	pcl::PointCloud<pcl::PointXYZ>::Ptr renderPoints(new pcl::PointCloud<pcl::PointXYZ>);
    pointsFORpolyline->emplace_back(using_point);
	pcl::copyPointCloud(*pointsFORpolyline, *renderPoints);
	renderWidget_->addPoints(renderPoints, "polyline_points", 176, 255, 0, 10);
}

void trainStation_::callBack_deletePolygonSelect(vector<Point>& polygon)
{
    this->selectedPolygon = polygon;
    polygonMode_delete();
}

void trainStation_::callBack_switchPolygonSelect(vector<Point>& polygon)
{
    this->selectedPolygon = polygon;
    polygonMode_switchSelect();
}

void trainStation_::get_parallel_track()
{
    int zy;
    QButtonGroup* Multi = new QButtonGroup(this);
    Multi->setExclusive(true);
    Multi->addButton(ui->leftBtn);
    Multi->addButton(ui->rightBtn);
    if (ui->leftBtn->isChecked())
    {
        zy = 0;
    }
    else if (ui->rightBtn->isChecked())
    {
        zy = 1;
    }
    else {

    }
    std::cout << "nihao" << endl;
    float step = (ui->trackW->text()).toFloat();
   // float step = 1.435;
    pointsFORpolyline2.reset(new PointCloudT);
    int num = pointsFORpolyline->points.size() / 3;

    std::cout << "pointsFORpolyline->points.size():" << pointsFORpolyline->points.size() << endl;

    vector<float> detx(num, 0), dety(num, 0);
    for (int i = 0; i < num; i++)
    {
        int k = rand() % (pointsFORpolyline->points.size() - 2);
        getTrack(step, k, zy, detx[i], dety[i]);
        //std::cerr << i << " = " << detx[i] << "   " << dety[i] << std::endl;
    }
   
    std::cout << "nihao"<< endl;

    float xx = accumulate(detx.begin(), detx.end(), 0.0) / static_cast<float>(num);
    float yy = accumulate(dety.begin(), dety.end(), 0.0) / static_cast<float>(num);
    xmid = xx / 2;
    ymid = yy / 2;

    std::cout << "nihao" << endl;
    //std::cerr << xx << "   " << yy << std::endl;
    std::cout << xx << "   " << yy << std::endl;
    pointsFORpolyline2->points.resize(pointsFORpolyline->points.size());
//#pragma omp parallel for
    for (int i = 0; i < pointsFORpolyline2->points.size(); i++)
    {
        pointsFORpolyline2->points[i].x = pointsFORpolyline->points[i].x /*+ xx*/;
        pointsFORpolyline2->points[i].y = pointsFORpolyline->points[i].y /*+ yy*/;
        pointsFORpolyline2->points[i].z = pointsFORpolyline->points[i].z;
        
    }

    std::cout << "nihao" << endl;
    std::cout << "pointsFORpolyline->points2.size():" << pointsFORpolyline2->points.size() << endl;
    //std::string filename_track_spiral = "E:\\Rail_BIM_Model_Construction\\result\\2.pcd";
    //pcl::io::savePCDFileASCII(filename_track_spiral, *pointsFORpolyline2);
    std::cout << "nihao" << endl;
    showOhterCurve();
}

void trainStation_::getTrack(float setp, int k, int zy, float &detX, float& detY)
{
    PointT pt1, pt2, pt3, pt4;
    pcl::copyPoint(pointsFORpolyline->points[k], pt1);
    pcl::copyPoint(pointsFORpolyline->points[k + 1], pt2);
    
    double d = setp;
    double x1 = pt1.x;
    double y1 = pt1.y;
    double x2 = pt2.x;
    double y2 = pt2.y;

    double y3, x3;

    double t3 = sqrt(pow(d, 2) / (1 + pow((y2 - y1), 2) / pow((x2 - x1), 2)));

    if (zy == 0)
    {
        t3 = -1 * t3;
    }
    y3 = y1 + t3;
    x3 = x1 - (y2 - y1) * (y3 - y1) / (x2 - x1);

    pt3.x = static_cast<float>(x3);

    pt3.y = static_cast<float>(y3);
    pt3.z = pt1.z;
     

    detX = pt3.x - pt1.x;
    detY = pt3.y - pt1.y;

    //std::cerr << pcl::euclideanDistance(pt1, pt3) << std::endl;

    //PointCloudT ct;
    //ct.points.emplace_back(pt1);
    //ct.points.emplace_back(pt2);
    //ct.points.emplace_back(pt3);
    //ct.points.emplace_back(pt4);
    //pcl::io::savePCDFileBinaryCompressed("C:\\Users\\asus\\Desktop\\s.pcd", ct);
}

void trainStation_::getMidLineTrack()
{
    pointsFORpolyline_mid.reset(new PointCloudT); 

    pointsFORpolyline_mid->points.resize(pointsFORpolyline->points.size());
#pragma omp parallel for
    for (int i = 0; i < pointsFORpolyline_mid->points.size(); i++)
    {
        pointsFORpolyline_mid->points[i].x = pointsFORpolyline->points[i].x + xmid;
        pointsFORpolyline_mid->points[i].y = pointsFORpolyline->points[i].y + ymid;
        pointsFORpolyline_mid->points[i].z = pointsFORpolyline->points[i].z;
    }
    //std::string filename_track_spiral = "E:\\Rail_BIM_Model_Construction\\result\\center_points_true.pcd";
    //pcl::io::savePCDFileASCII(filename_track_spiral, *pointsFORpolyline_mid);
    showMidlineCurve();
}
//----------------------------------------------------------------------------------------------------------//

void WorktrainStation0::run()
{
    cloud.KdTree_mycloud.reset(new pcl::search::KdTree<PointT>);
    cloud.KdTree_mycloud->setInputCloud(cloud.cloud);
}
void WorktrainStation1::run()
{
    if (propertyValue == 1)
    {
        if (intensity.size() != cloud.points.size())
        {
            intensity.resize(cloud.points.size(), 0);
        }
#pragma omp parallel for
        for (int i = 0; i < intensity.size(); i++)
        {
            cloud.points[i].intensity = intensity[i];
        }
    }
    else if (propertyValue == 2)
    {
        if (normal_ang.size() == 0)
        {
           // QMessageBox::information(this, tr("Error"), tr("choose one mode"));
            return;
        }
        else
        {
#pragma omp parallel for
            for (int i = 0; i < normal_ang.size(); i++)
            {
                cloud.points[i].intensity = normal_ang[i];
            }
            
        }
    }
    else if (propertyValue == 3)
    {
        XG::modularFunction mfun;
        vector<Eigen::Vector3d> Lamda;
        pcl::PointCloud<pcl::Normal> normal;
        pcl::PointCloud<pcl::PointXYZRGBA> cloud_rgb;
        pcl::copyPointCloud(cloud, cloud_rgb);
        Lamda = mfun.getNormal_PCAEstimate(cloud_rgb, normal, r);

        vector<double> linear, plan, scatter;
        for (int i = 0; i < Lamda.size(); i++)
        {
            if (!isnan(Lamda[i](0)) || !isnan(Lamda[i](1)) || !isnan(Lamda[i](2)))
            {
                double s = Lamda[i](0) + Lamda[i](1) + Lamda[i](2);
                Eigen::Vector3d e;
                e << Lamda[i](0) / s, Lamda[i](1) / s, Lamda[i](2) / s;

                cloud.points[i].intensity = int(65535 * (e(0) - e(1)) / e(0));
                

                //pcl::PointXYZI pt;
                //pt.x = cloud_raw->points[i].x; pt.y = cloud_raw->points[i].y; pt.z = cloud_raw->points[i].z;
                //cloud_int->points.emplace_back(pt);
            }
        }
    }
    else
    {

    }
     
}

void WorktrainStation2::run()
{
    if (growType != 2 && growType != 3)
    {
        
        XG::modularFunction mfn;
        mfn.getNormal_PCAEstimate(cloud, normal, 0, 12);
        mfn.removeNaN(cloud, normal);
                
        pcl::search::KdTree<PointT>::Ptr tree(new pcl::search::KdTree<PointT>);
        tree->setInputCloud(cloud.makeShared());
        vector<vector<int>> cluster;
        plane_grow(cloud, normal, tree, cluster);

        vector<int> it;
        for (int i = 0; i < selectPoints.points.size(); i++)
        {
            PointT pt;
            pt.x = selectPoints.points[i].x, pt.y = selectPoints.points[i].y, pt.z = selectPoints.points[i].z;
            vector<int> idx(1);
            vector<float> sqt(1);
            tree->nearestKSearch(pt, 1, idx, sqt);
            bool run = true;
            for (int j = 0; j < cluster.size(); j++)
            {
                if (run)
                {
                    int r = mfn.checkInList_(idx[0], cluster[j]);
                    if (r != -1)
                    {
                        //it[i] = r;
                        it.insert(it.end(), cluster[j].begin(), cluster[j].end());
                        run = false;
                    }
                }
                
            }
        }
        pcl::PointIndices::Ptr inliers(new pcl::PointIndices());
        inliers->indices = it;
        pcl::ExtractIndices<PointT> ext;
        ext.setInputCloud(cloud.makeShared());
        ext.setIndices(inliers);
        ext.setNegative(!inver);
        ext.filter(outCloud);
    }
    else if (growType == 2)
    {
        property_grow();
        
    }
    else if (growType == 3)
    {
        facade_grow();
    }
}


void WorktrainStation2::plane_grow(PointCloudT cloudrgb, pcl::PointCloud<pcl::Normal> normal,pcl::search::KdTree<PointT>::Ptr tree, vector<vector<int>> & cluster_idx)
{
    

    pcl::RegionGrowing<PointT, pcl::Normal> reg;//创建区域生长分割对象
    reg.setMinClusterSize(30);//设置一个聚类需要的最小点数
   
    reg.setSearchMethod(tree);//设置搜索方法
    reg.setNumberOfNeighbours(24);//设置搜索的临近点数目
    reg.setInputCloud(cloudrgb.makeShared());//设置输入点云
   // if (Bool_Cuting)reg.setIndices(indices);//通过输入参数设置，确定是否输入点云索引
    reg.setInputNormals(normal.makeShared());//设置输入点云的法向量
    reg.setSmoothnessThreshold(10.0 / 180.0 * M_PI);//设置平滑阈值
    reg.setCurvatureThreshold(1.0);//设置曲率阈值
    std::vector <pcl::PointIndices> clusters;
    reg.extract(clusters);
    cluster_idx.resize(clusters.size());
    for (int i = 0; i < cluster_idx.size(); i++)
    {
        cluster_idx[i] = clusters[i].indices;
    }
   // PointCloudT::Ptr colored_cloud = reg.getColoredCloudRGBA();

}

void WorktrainStation2::facade_grow()
{

}

void WorktrainStation2::property_grow()
{
    XG::modularFunction mfn;
    vector<float> intensity(cloud_select_intensity.points.size());
#pragma omp parallel for
    for (int i = 0; i < cloud_select_intensity.points.size(); i++)
    {
        intensity[i] = cloud_select_intensity.points[i].intensity;
    }
    mfn.Normalization(intensity);
    float radio_1 = 0;
    float ref_distribution = meanDistribution(intensity, radio_1);
    /*std::cerr << ref_distribution << std::endl;*/

    vector<float> intensity_rest(cloud_rest_intensity.points.size(), -1);
#pragma omp parallel for
    for (int i = 0; i < cloud_rest_intensity.points.size(); i++)
    {
        intensity_rest[i] = cloud_rest_intensity.points[i].intensity;
    }
    mfn.Normalization(intensity_rest);


    pcl::search::KdTree<pcl::PointXYZI>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZI>);
    tree->setInputCloud(cloud_rest_intensity.makeShared());
     

    vector<int> juge(intensity_rest.size(), -1);


    for (int i = 0; i < intensity_rest.size(); i++)
    {
        if (juge[i] >= 0)
        {
            continue;
        }
        else
        {
            juge[i] = 0;
        }
        vector<int> idx;
        vector<float> sqt;
        tree->radiusSearch(cloud_rest_intensity.points[i], 0.2, idx, sqt);

        if (idx.size() < 10)
        {
            continue;
        }

        float radio_test = -1;
        float mean_dis = -1;
        mean_dis = meanDistribution(intensity_rest, idx, radio_test);
        if (abs(radio_test - radio_1) < 0.1)
        {
            if (abs(mean_dis - ref_distribution) < 0.2)
            {
                for (int j = 0; j < idx.size(); j++)
                {
                    juge[idx[j]] = 1;
                }
            }
        }

    }
    
    PointCloudT pzz;
    vector<int> idxxx;
    for (int i = 0; i < intensity_rest.size(); i++)
    {
        if (juge[i] != 1) { idxxx.emplace_back(i); };
    }
    pcl::copyPointCloud(cloud_rest_intensity, idxxx, pzz);
    //pcl::io::savePCDFileBinaryCompressed("C:\\Users\\asus\\Desktop\\rest.pcd", pzz);


}

float WorktrainStation2::meanDistribution(vector<float>& np, float & radio)
{ 
    //需要归一化到 【0，1】
    vector<double> grid(10, 0);
    for (int i = 0; i < np.size(); i++)
    {
        grid[int(np[i] / 0.1)] += 1;
    }




    double num = static_cast<double>(np.size());
    vector<double> count_rate(10, 0);
    for (int i = 0; i < count_rate.size(); i++)
    {
        count_rate[i] = static_cast<double>(grid[i]) / num;
         
    }

    double balance_rate = 0.1;
    double sum = 0;
    double ss = 9;
    double f = 0;
    for (int i = 0; i < 10; i++)
    {
        if (grid[i] > 10)
        {
            f += 1;
        }
        if (count_rate[i] == 0)
        {
            sum += 0;
        }
        else {
            sum += count_rate[i] * std::log(count_rate[i] / balance_rate);
        }
    }
    radio = static_cast<float>(f * 0.1);
    return static_cast<float>(sum);
}


float WorktrainStation2::meanDistribution(vector<float>& nnp, vector<int> & idx, float& radio)
{

    vector<float> np(idx.size(),0);
    for (int i = 0; i < idx.size(); i++)
    {
        np[i] = nnp[idx[i]];
    }

    //需要归一化到 【0，1】
    //需要归一化到 【0，1】
    vector<double> grid(10, 0);
    for (int i = 0; i < np.size(); i++)
    {
        grid[int(np[i] / 0.1)] += 1;
    }
    double num = static_cast<double>(np.size());
    vector<double> count_rate(10, 0);
    for (int i = 0; i < count_rate.size(); i++)
    {
        count_rate[i] = static_cast<double>(grid[i]) / num;

    }

    double balance_rate = 0.1;
    double sum = 0;
    double ss = 9;
    double f = 0;
    for (int i = 0; i < 10; i++)
    {
        if (grid[i] > 10)
        {
            f += 1;
        }
        if (count_rate[i] == 0)
        {
            sum += 0;
        }
        else {
            sum += count_rate[i] * std::log(count_rate[i] / balance_rate);
        }

    }
    radio = static_cast<float>(f * 0.1);
    return static_cast<float>(sum);
}



void WorktrainStation3::run()
{
    XG::modularFunction mfn;

    mfn.downSample(cloud_return, 0.02);
    vector<vector<pcl::PointCloud<pcl::PointXYZI>>> grid_clouds_id;

    mfn.toGrid(cloud_return, grid_clouds_id, 0.2);



    pcl::PointCloud<pcl::PointXYZI> myselec;
    for (int i = 0; i < grid_clouds_id.size(); i++)
    {
        for (int j = 0; j < grid_clouds_id[i].size(); j++)
        {

            if (grid_clouds_id[i][j].points.size() == 0)
            {
                continue;
            }

            float d = mfn.getMaxDiff(grid_clouds_id[i][j], "z");
            if (d < 0.3)
            {

                myselec += grid_clouds_id[i][j];

            }
            else
            {
                float minZ = mfn.getMinZ(grid_clouds_id[i][j]);
                int sum = 0;
                float a = minZ + 5;
                float b = minZ + 0.5;
                bool run = true;
                for (int k = 0; k < grid_clouds_id[i][j].points.size(); k++)
                {
                    if (grid_clouds_id[i][j].points[k].z > b && grid_clouds_id[i][j].points[k].z < a)
                    {
                        sum += 1;
                    }
                    if (sum >= 1)
                    {
                        run = false;
                        break;
                    }
                }

                if (run)
                {
                    vector<int> ig;
                    for (int k = 0; k < grid_clouds_id[i][j].points.size(); k++)
                    {
                        if (grid_clouds_id[i][j].points[k].z < b)
                        {
                            ig.emplace_back(k);
                        }
                    }
                    pcl::PointCloud<pcl::PointXYZI> ctt;
                    pcl::copyPointCloud(grid_clouds_id[i][j], ig, ctt);
                    myselec += ctt;
                }

            }
        }
    }
    pcl::copyPointCloud(myselec, cloud_return);
    myselec.points.resize(0);
    myselec.clear();

    //pcl::io::savePCDFileBinaryCompressed("C:\\Users\\asus\\Desktop\\q0.pcd", cloud_return);


    pcl::PointCloud<pcl::PointXYZRGBA> myselec_rgb;
    pcl::copyPointCloud(cloud_return, myselec_rgb);
    cloud_return.points.resize(0);
    cloud_return.clear();

    pcl::PointCloud<pcl::Normal>  normal;
    std::map<uint32_t, XG::SuperVoxelPara> superVoxel;

    mfn.getSuperVoxel(myselec_rgb, normal, 20, 20, 0.5, superVoxel);
    pcl::copyPointCloud(myselec_rgb, cloud_return);

/*
    pcl::search::KdTree<pcl::PointXYZRGBA>::Ptr tree(new  pcl::search::KdTree<pcl::PointXYZRGBA>);
    tree->setInputCloud(myselec_rgb.makeShared());
    vector<int> jug(myselec_rgb.points.size(), 0);
#pragma omp parallel for
    for (int i = 0; i < myselec_rgb.points.size(); i++)
    {
        vector<int> idx;
        vector<float> sqt;
       // PointT pt;
       // pt.x = -528.6820, pt.y = -317.5625, pt.z = 2651.6428;
        tree->radiusSearch(myselec_rgb.points[i], 0.3, idx, sqt);
        float maxZ = 0;
        float zmt = mfn.getMaxDiff(myselec_rgb, idx, "z", maxZ);
       // std::cerr << zmt <<"   "<<maxZ<< std::endl;
        if ( zmt > 0.05)
        {
            if (abs(myselec_rgb.points[i].z - maxZ) < 0.03)
            {
                jug[i] = 1;
            }
        }
    }
    vector<int> idxx;
    for (int i = 0; i < myselec_rgb.points.size(); i++)
    {
        if (jug[i] == 1)
        {
            idxx.emplace_back(i);
        }
    }
    pcl::copyPointCloud(myselec_rgb, idxx, cloud_return);
    //pcl::io::savePCDFileBinaryCompressed("C:\\Users\\asus\\Desktop\\q2.pcd", myselec_rgb);
*/

}

void WorktrainStation4::run()
{
    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_filter1(new pcl::PointCloud<pcl::PointXYZI>);
    //pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_filter2(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::RadiusOutlierRemoval<pcl::PointXYZI> sor;
    sor.setInputCloud(cloud_return.makeShared());
    sor.setRadiusSearch(0.1);
    sor.setMinNeighborsInRadius(10);
    sor.setNegative(false);
    sor.filter(*cloud_filter1);

    pcl::search::KdTree<pcl::PointXYZI>  tree;
    tree.setInputCloud(cloud_filter1);

    vector<int> jug(cloud_filter1->points.size(), -1);
#pragma omp parallel for
    for (int i = 0; i < cloud_filter1->points.size(); i++)
    {
        vector<int> idx1, idx2;
        vector<float> sqt;

        tree.radiusSearch(cloud_filter1->points[i], 0.2, idx1, sqt);
        tree.radiusSearch(cloud_filter1->points[i], 0.5, idx2, sqt);
        if (idx2.size() - idx1.size() > 1.5 * idx1.size())
        {
            jug[i] = 1;
        }
    }

    vector<int> idx;
    for (int i = 0; i < jug.size(); i++)
    {
        if (jug[i] == 1)
        {
            idx.emplace_back(i);
        }
    }

    pcl::copyPointCloud(*cloud_filter1, idx, cloud_return);
}

/*横断面模块*/
void trainStation_::dataSample()//数据简化
{
 ///************************************************************************************************************************************************************************************/
    mycloud.cloud.reset(new PointCloudT);
    emit checkEditClouds();

    if (mycloud.cloud->points.size() < 1)
    {
        QMessageBox::information(this, tr("Error"), tr("no points are selected."));
        return;
    }
    
    ui->selectSeedPointsBtn->setEnabled(false);
    ui->insertPointBtn->setEnabled(false);
    ui->byhandsBtn->setEnabled(false);
    ui->conformBtn_1->setEnabled(false);
    ui->segmentBtn_2Btn->setEnabled(false);
    ui->BackBtn->setEnabled(false);
    ui->conformBtn_2->setEnabled(false);
    ui->insertPointBtn_6->setEnabled(false);
    ui->insertPointBtn_7->setEnabled(false);
    ui->insertPointBtn_5->setEnabled(true);
    ui->pushButton_8->setEnabled(true);
    ui->insertPointBtn_2->setEnabled(false);
    ui->insertPointBtn_3->setEnabled(false);
    ui->insertPointBtn_4->setEnabled(false);

    ui->openFile->setEnabled(true);
    ui->openFile_2->setEnabled(true);
    ui->generateSection1_2->setEnabled(true);
    ui->generateSection1->setEnabled(true);
    ui->pushButton_3->setEnabled(true);
    ui->pushButton->setEnabled(true);
    ui->pushButton_9->setEnabled(true);
    ui->pushButton_7->setEnabled(true);
    ui->pushButton_6->setEnabled(true);
    ui->pushButton_5->setEnabled(true);
    ui->pushButton_4->setEnabled(true);
    ui->pushButton_2->setEnabled(true);
    ui->pushButton_10->setEnabled(true);



    if (mycloud.cloud->points.size() < 200000000)
    {
        QMessageBox::information(NULL, "", "数据无需简化！");
        return;
    }

    double random_size = 0.5;
    if (mycloud.cloud->points.size() >= 200000000)
    {
        random_size = double(200000000) / mycloud.cloud->points.size();
    }
    
    MyCloudPtr cloud_sub_new=std::make_shared<MyCloud>();// 这里新定义一个降采样后的点云 == 》对应的 vector<float> intensity
    vector<float> intensity;
    int num = mycloud.cloud->points.size() * random_size;
    vector<int> idj(mycloud.cloud->points.size(), -1);
    for (int i = 0; i < mycloud.cloud->points.size(); i++)
    {
        idj[i] = i;
    }
    vector<int> usedId_(idj);
    randVec(num, usedId_);
    pcl::copyPointCloud(*(mycloud.cloud), usedId_, *cloud_sub_new->cloud);
    intensity.resize(num);
#pragma omp parallel for
    for (int ig = 0; ig < num; ig++)
    {
        intensity[ig] = mycloud.intensity[usedId_[ig]];
    }
   
    MyCloudPtr myCloud_ = std::make_shared<MyCloud>();
    myCloud_->points_num = cloud_sub_new->cloud->size();
    myCloud_->pointSize = 1;
    myCloud_->intensity = intensity;
    myCloud_->hasRgb = true;
    myCloud_->hasMesh = false;
    myCloud_->hasoffset = true;
    myCloud_->offset.x() = mycloud.offset.x();
    myCloud_->offset.y() = mycloud.offset.y();
    myCloud_->offset.z() = mycloud.offset.z();
    myCloud_->cloud->resize(cloud_sub_new->cloud->size());
    myCloud_->haslabel = false;

    myCloud_->cloudScale.x = mycloud.cloudScale.x;
    myCloud_->cloudScale.y = mycloud.cloudScale.y;
    myCloud_->cloudScale.z = mycloud.cloudScale.z;

    myCloud_->cloudId = mycloud.cloudId + "downSample";
    myCloud_->fileBaseName = mycloud.fileBaseName + "downSample";
    myCloud_->fileName = myCloud_->fileBaseName + ".las";

    *myCloud_->cloud = *cloud_sub_new->cloud;
    QMessageBox::information(NULL, "", "数据简化完成！");
    emit DownSample(myCloud_, mycloud.cloudId);
}

inline vector<string> getFilesList(string dir)//獲取文件夾下所以文件的路徑
{
    vector<string> allPath;
    // 在目录后面加上"\\*.*"进行第一次搜索
    string dir2 = dir + "\\*.*";

    intptr_t handle;
    _finddata_t findData;

    handle = _findfirst(dir2.c_str(), &findData);
    if (handle == -1) {// 检查是否成功
        cout << "can not found the file ... " << endl;
        return allPath;
    }
    do
    {
        if (findData.attrib & _A_SUBDIR) 
        {
            //若该子目录为"."或".."，则进行下一次循环，否则输出子目录名，并进入下一次搜索
            if (strcmp(findData.name, ".") == 0 || strcmp(findData.name, "..") == 0)
                continue;

        // 在目录后面加上"\\"和搜索到的目录名进行下一次搜索
        string dirNew = dir + "\\" + findData.name;
        vector<string> tempPath = getFilesList(dirNew);
        allPath.insert(allPath.end(), tempPath.begin(), tempPath.end());
        }
        else //不是子目录，即是文件，则输出文件名和文件的大小
        {
            string filePath = dir + "\\" + findData.name;
            allPath.push_back(filePath);
            //cout << filePath << "\t" << findData.size << " bytes.\n";
        }
    } while (_findnext(handle, &findData) == 0);
    _findclose(handle);    // 关闭搜索句柄
    return allPath;
}

inline void getFolder(string path, vector<string>& folder)//獲取目錄下文件夾的名字
{
    intptr_t hFile = 0;
    _finddata_t fileInfo;
    string p;
    if ((hFile = _findfirst(p.assign(path).append("\\*.*").c_str(), &fileInfo)) != -1)
    {
        do
        {
            //如果是目录，存入列表
            if ((fileInfo.attrib & _A_SUBDIR))
            {

                if (strcmp(fileInfo.name, ".") != 0 && strcmp(fileInfo.name, "..") != 0)
                    folder.push_back(fileInfo.name);
            }
            else
            {
                continue;

            }
        } while (_findnext(hFile, &fileInfo) == 0);
    }
    _findclose(hFile);
}

void trainStation_::openExistingProject()//读入已有项目
{
    QString directoryName = QFileDialog::getExistingDirectory(
        this, tr("open"),         // 指定弹窗标题
        "./Data/"                        // 指定文件路径
       );                     // 指定读取的文件类型

    if (directoryName.isEmpty()) return;
    vector<vector<label_points>> exitingLabels;
    vector<vector<Vector3d>> exitingPtClouds;
    vector<vector<double>> exitingSectionsProperty;
    /*string dir1 = "C:\\Users\\Administrator\\Desktop\\SectionResults_Files\\SectionsProject_File_RealTime";*/
    string dir1 = directoryName.toStdString();
    replace(dir1.begin(), dir1.end(), '/', '\\');
    /*vector<string>allPath = getFilesList(dir);*/
    vector<string> folder;
    getFolder(dir1, folder);
    cout << folder.size() << endl;
    for (int i = 0; i < folder.size(); i++)
        cout << folder[i] << endl;
    for (int i = 0; i < folder[i].size(); i++)
    {
        if (folder[i] == "sectionCenterPts_Files")
        {
            string directoryPath = directoryName.toStdString();
            replace(directoryPath.begin(), directoryPath.end(), '/', '\\');
            string dir1 = directoryPath +"\\"+ folder[i];
            vector<string>allPath = getFilesList(dir1);
            QString fileName = QString::fromStdString(allPath[0]);
            if (fileName.isEmpty()) return;
            std::string f = fileName.toStdString();
            ifstream inf;     //用ifstream类定义输入对象
            string line, s;
            inf.open(f);  //注意输出流要先打开文件！！！
            while (getline(inf, line)) //获取一行内容
            {
                istringstream stream(line);
                int i = 0;
                vector<double> SectionsProperty;
                while (stream >> s)
                {
                    i++;
                    double id = stod(s);
                    SectionsProperty.push_back(id);
                }
                exitingSectionsProperty.push_back(SectionsProperty);
                SectionsProperty.clear();
            }
            inf.close();
        }
        if (folder[i] == "sectionKeyPts_Files")
        {
            string directoryPath = directoryName.toStdString();
            replace(directoryPath.begin(), directoryPath.end(), '/', '\\');
            string dir1 = directoryPath + "\\" + folder[i];
            vector<string>allPath = getFilesList(dir1);
            vector<int> filenames;
            for (int j = 0; j < allPath.size(); j++)
            {
                string dir = allPath[j];
                string::size_type iPos = dir.find_last_of('\\') + 1;
                string filename = dir.substr(iPos, dir.length() - iPos);
                string name = filename.substr(0, filename.rfind("."));
                filenames.push_back(atoi(name.c_str()));
            }
            sort(filenames.begin(), filenames.end());
            for (int i = 0; i < filenames.size(); i++)
            {
                vector<label_points> exitingLabel;
                string filePath = dir1 + "\\" + to_string(filenames[i]) + ".txt";
                QString fileName = QString::fromStdString(filePath);
                if (fileName.isEmpty()) return;
                std::string f = fileName.toStdString();
                ifstream inf;     //用ifstream类定义输入对象
                string line, s;
                inf.open(f);  //注意输出流要先打开文件！！！

                while (getline(inf, line)) //获取一行内容
                {
                    istringstream stream(line);
                    int i = 0;
                    vector<double> double_label_value;
                    string string_label_value;
                    while (stream >> s)
                    {
                        i++;
                        if (i == 7)
                        {
                            string_label_value = s;
                        }
                        else
                        {
                            double id = stod(s);
                            double_label_value.push_back(id);
                        }
                    }
                    label_points label;
                    label.point_3D[0] = double_label_value[0];
                    label.point_3D[1] = double_label_value[1];
                    label.point_3D[2] = double_label_value[2];
                    label.pos[0] = double_label_value[3];
                    label.pos[1] = double_label_value[4];
                    label.label_index = double_label_value[5];
                    label.label_text = QString::fromStdString(string_label_value);
                    exitingLabel.push_back(label);
                    double_label_value.clear();
                }
                inf.close();
                exitingLabels.push_back(exitingLabel);
                exitingLabel.clear();
            }
        }
        if (folder[i] == "sectionPts_Files")
        {
            string directoryPath = directoryName.toStdString();
            replace(directoryPath.begin(), directoryPath.end(), '/', '\\');
            string dir1 = directoryPath + "\\" + folder[i];
            vector<string>allPath = getFilesList(dir1);
            vector<int> filenames;
            for (int j = 0; j < allPath.size(); j++)
            {
                string dir = allPath[j];
                string::size_type iPos = dir.find_last_of('\\') + 1;
                string filename = dir.substr(iPos, dir.length() - iPos);
                string name = filename.substr(0, filename.rfind("."));
                filenames.push_back(atoi(name.c_str()));
            }
            sort(filenames.begin(), filenames.end());
            for (int i = 0; i < filenames.size(); i++)
            {
                vector<Vector3d> exitingPtCloud;
                string filePath = dir1 + "\\" + to_string(filenames[i]) + ".txt";
                QString fileName = QString::fromStdString(filePath);
                if (fileName.isEmpty()) return;
                std::string f = fileName.toStdString();
                ifstream inf;     //用ifstream类定义输入对象
                string line, s;
                inf.open(f);  //注意输出流要先打开文件！！！

                while (getline(inf, line)) //获取一行内容
                {
                    istringstream stream(line);
                    int i = 0;
                    vector<double> Pt;
                    while (stream >> s)
                    {
                        i++;
                        double id = stod(s);
                        Pt.push_back(id);
                    }
                    Vector3d point;
                    point[0] = Pt[0];
                    point[1] = Pt[1];
                    point[2] = Pt[2];
                    exitingPtCloud.push_back(point);
                    Pt.clear();
                }
                inf.close();
                exitingPtClouds.push_back(exitingPtCloud);
                exitingPtCloud.clear();
            }
        }
    }

    for (int i = 0; i < exitingPtClouds.size(); i++)
    {
        MyCloudPtr mycloud_vec_;
        mycloud_vec_.reset(new MyCloud);
        pcl::PointCloud<pcl::PointXYZ>::Ptr mysection_(new pcl::PointCloud<pcl::PointXYZ>);
        for (int j = 0; j < exitingPtClouds[i].size(); j++)
        {
            pcl::PointXYZ p;
            PointT P;
            p.x = exitingPtClouds[i][j][0] - mycloud.offset.x();
            p.y = exitingPtClouds[i][j][1] - mycloud.offset.y();
            p.z = exitingPtClouds[i][j][2] - mycloud.offset.z();
            P.x = exitingPtClouds[i][j][0] - mycloud.offset.x();
            P.y = exitingPtClouds[i][j][1] - mycloud.offset.y();
            P.z = exitingPtClouds[i][j][2] - mycloud.offset.z();
            mysection_->push_back(p);
            mycloud_vec_->cloud->push_back(P);
        }
        mycloud_vec_->fileBaseName = to_string(i+1);
        mycloud_vec.push_back(mycloud_vec_);
        mycloud_section.push_back(mysection_);
    }

    int sections_num = 0;
    for (int i = 0; i < mycloud_vec.size(); i++)
    {
        if ((i + 1) % 15 == 0)
        {
            QString crossCloudName = tr("section") + QString::number((i + 1) - 15 + 1) + tr("-") + QString::number((i + 1));
            ui->comboBox_3->addItem(crossCloudName);
            emit comboBox_3_addItem(crossCloudName);
            sections_num++;
        }
    }
    if ((mycloud_vec.size() - sections_num * 15) != 0)
    {
        QString crossCloudName = tr("section") + QString::number(sections_num * 15 + 1) + tr("-") + QString::number(mycloud_vec.size());
        ui->comboBox_3->addItem(crossCloudName);
        emit comboBox_3_addItem(crossCloudName);
    }

    for (int i = 0; i < exitingSectionsProperty.size(); i++)
    {
        Vector6d PtAndNormal;
        Vector3d stakeID;
        Vector3d Normal;
        PtAndNormal[0] = exitingSectionsProperty[i][1] - mycloud.offset.x();
        PtAndNormal[1] = exitingSectionsProperty[i][2] - mycloud.offset.y();
        PtAndNormal[2] = exitingSectionsProperty[i][3] - mycloud.offset.z();
        PtAndNormal[3] = exitingSectionsProperty[i][4];
        PtAndNormal[4] = exitingSectionsProperty[i][5];
        PtAndNormal[5] = exitingSectionsProperty[i][6];
        Normal[0] = exitingSectionsProperty[i][4];
        Normal[1] = exitingSectionsProperty[i][5];
        Normal[2] = exitingSectionsProperty[i][6];
        sectionNormal_.push_back(PtAndNormal);//法向及斷面中點
        sectionNormal.push_back(Normal);
        stakeID[0] = int(exitingSectionsProperty[i][0]) / 1000;
        stakeID[1] = fmod(exitingSectionsProperty[i][0], 1000);
        stakeID_distance_section.push_back(stakeID);//斷面里程
    }

#pragma omp parallel for
    for (int i = 0; i < mycloud_section.size(); i++)
    {
        Eigen::Vector3f normal, nor_cen;

        vector<key_point> key_pt;
        pcl::PointCloud<pcl::PointXYZ> keyCloud;

        normal[0] = float(sectionNormal_[i][3]);
        normal[1] = float(sectionNormal_[i][4]);
        normal[2] = float(sectionNormal_[i][5]);

        nor_cen[0] = float(sectionNormal_[i][0]);
        nor_cen[1] = float(sectionNormal_[i][1]);
        nor_cen[2] = float(sectionNormal_[i][2]);

        pcl::PointCloud<pcl::PointXYZ>  trans_cloud;
        double k = -1 * (normal[0] / normal[1]);
        double b = nor_cen[1] - k * nor_cen[0];
        double k1 = -1 / k;

        for (int j = 0; j < mycloud_section[i]->size(); j++)
        {
            pcl::PointXYZ pt = mycloud_section[i]->points[j];
            double b1 = pt.y - k1 * pt.x;
            float x = (b1 - b) / (k - k1);
            float y = k1 * x + b1;
            pt.x = x; pt.y = y;
            trans_cloud.push_back(pt);
        }
        pcl::copyPointCloud(trans_cloud, *mycloud_vec[i]->cloud);
    }


    key_pt_vec.resize(exitingLabels.size());
    sectionKeyCloud_vec.resize(exitingLabels.size());
    for (int i = 0; i < exitingLabels.size(); i++)
    {
        std::vector<label_points> label_vec_v;
        for (int j = 0; j < exitingLabels[i].size(); j++)
        {
            pcl::PointXYZ pt;
            pt.x = exitingLabels[i][j].point_3D[0] - mycloud.offset.x();
            pt.y = exitingLabels[i][j].point_3D[1] - mycloud.offset.y();
            pt.z = exitingLabels[i][j].point_3D[2] - mycloud.offset.z();
            label_points temp_label;
            temp_label.point_3D[0] = pt.x;
            temp_label.point_3D[1] = pt.y;
            temp_label.point_3D[2] = pt.z;
            temp_label.pos = exitingLabels[i][j].pos;
            Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(temp_label.point_3D);
            temp_label.label_index = exitingLabels[i][j].label_index;

            QLabel* label = new QLabel(this->renderWidget_);

            label->setAttribute(Qt::WA_TranslucentBackground, true);
            temp_label.label_text = exitingLabels[i][j].label_text;
            label->setText(temp_label.label_text);
            label->move(label_Pos.x(), label_Pos.y());
            label->setGeometry(label_Pos.x(), label_Pos.y(), 150, 20);
            QFont font("Arial", 10);
            label->setFont(font);

            temp_label.label = label;
            label_vec.push_back(temp_label);
            label_vec_v.push_back(temp_label);

            feature_Points.push_back(pt);

            key_point kp;
            kp.Name = temp_label.label_text.toStdString();
            kp.pt = pt;
            key_pt_vec[i].push_back(kp);
            sectionKeyCloud_vec[i].push_back(pt);
        }
        label_vec_sec.push_back(label_vec_v);
    }
}

void trainStation_::inputCenterLine()//导入中线文件
{
    clearSection();//
    /* mycloud.cloud.reset(new PointCloudT);
     emit checkEditClouds();*/

    if (mycloud.cloud->points.size() < 1)
    {
        QMessageBox::information(this, tr("Error"), tr("no points are selected."));
        return;
    }

    if (trainCenterPt.size() > 0 && breakPointID.size() > 0)
    {
        for (int i = 0; i < breakPointID.size() - 1; i++)
        {
            renderWidget_->removePointCloud("centerPoints" + QString::number(i));
        }
    }

    trainCenterPt.clear();

    connect(renderWidget_->toolCamera.get(), &ToolCamera::posChanged, this, &trainStation_::update_label_pos, Qt::UniqueConnection);

    if (label_vec_1.size() > 0)
    {
        for (int i = 0; i < label_vec_1.size(); i++)
        {
            label_vec_1[i].label->clear();
        }
        renderWidget_->removeAllShapes();
    }

    centerPointChains.clear();
    breakPointID.clear();

    QString fileName = QFileDialog::getOpenFileName(
        this, tr("open"),         // 指定弹窗标题
        "./Data/",                        // 指定文件路径
        tr("*.txt"));                     // 指定读取的文件类型

    if (fileName.isEmpty()) return;
    std::string f = fileName.toStdString();
    ifstream inf;     //用ifstream类定义输入对象
    string line, s;
    inf.open(f);  //注意输出流要先打开文件！！！

    int file_kinds_flag = 0;//标记读取的文件是既有线还是设计中线
    vector<vector<double>> points1;
    vector<Eigen::Vector3d> points_raw;

    while (getline(inf, line)) //获取一行内容
    {
        istringstream stream(line);
        int i = 0;
        vector<double> p;
        while (stream >> s)
        {
            double id = stod(s);
            p.push_back(id);
            i++;
        }
        points1.push_back(p);
        p.clear();
    }
    inf.close();
    if (points1[0].size() == 3)
    {
        file_kinds_flag = 0;
        for (int i = 0; i < points1.size(); i++)
        {
            Vector3d p;
            p[0] = points1[i][0];
            p[1] = points1[i][1];
            p[2] = points1[i][2];
            points_raw.push_back(p);
        }
    }
    if (points1[0].size() == 10)
    {
        file_kinds_flag = 1;
        stakeID_distance_2.clear();
        for (int i = 0; i < points1.size(); i++)
        {
            Vector3d stakeIdDistance;
            stakeIdDistance[0] = int(points1[i][0]) / 1000;
            stakeIdDistance[1] = fmod((points1[i][0]), 1000);
            stakeIdDistance[2] = 0;
            stakeID_distance_2.push_back(stakeIdDistance);

            vector<Vector3d> l_r_c;
            Vector3d l_p, r_p, cc_p;
            l_p[0] = points1[i][1];
            l_p[1] = points1[i][2];
            l_p[2] = points1[i][3];
            r_p[0] = points1[i][4];
            r_p[1] = points1[i][5];
            r_p[2] = points1[i][6];
            cc_p[0] = points1[i][7];
            cc_p[1] = points1[i][8];
            cc_p[2] = points1[i][9];
            l_r_c.push_back(l_p);
            l_r_c.push_back(r_p);
            l_r_c.push_back(cc_p);
            trainCenterPt.push_back(l_r_c);
            l_r_c.clear();
            points_raw.push_back(cc_p);
        }
    }
    points1.clear();

    for (int i = 0; i < points_raw.size(); i++)//xyz均需去中心化
    {
        points_raw[i][0] -= mycloud.offset.x();
        points_raw[i][1] -= mycloud.offset.y();
        points_raw[i][2] -= mycloud.offset.z();
    }

    ui->centerPtFileAddress->setText(fileName);

    if (!fileName.isEmpty())
    {
        pcl::PointCloud<pcl::PointXYZ>::Ptr  points_raw_(new pcl::PointCloud<pcl::PointXYZ>);
        for (int i = 0; i < points_raw.size(); i++)
        {
            pcl::PointXYZ p;
            p.x = points_raw[i][0];
            p.y = points_raw[i][1];
            p.z = points_raw[i][2];
            points_raw_->push_back(p);
        }
        double first_dis = sqrt((points_raw_->points[0].x - points_raw_->points[1].x) * (points_raw_->points[0].x - points_raw_->points[1].x) + (points_raw_->points[0].y - points_raw_->points[1].y) * (points_raw_->points[0].y - points_raw_->points[1].y));

        if (first_dis > 0.1)
        {
            insertLinePoints(*points_raw_, 0.01);//插值成1cm一个的点
        }

        cloud_c.clear();
        for (int i = 0; i < points_raw_->points.size(); i++)
        {
            pcl::PointXYZ c_p;
            c_p = points_raw_->points[i];
            cloud_c.push_back(c_p);
        }

        breakPointID.push_back(0);
        breakPointID.push_back(cloud_c.size() - 1);

        MyCloudPtr newPcd;
        newPcd.reset(new MyCloud);
        for (int i = 0; i < cloud_c.size(); i++)
        {
            PointT P;
            P.x = cloud_c.points[i].x;
            P.y = cloud_c.points[i].y;
            P.z = cloud_c.points[i].z;
            newPcd->cloud->points.push_back(P);
        }

        newPcd->toPointCloudGL();
        newPcd->setName("centerPoints");
        QColor color_ = Qt::yellow;
        Eigen::Vector4i singleColor(color_.red(), color_.green(), color_.blue(), 255);
        newPcd->setSingleColor(singleColor);
        newPcd->setAttributeMode(RENDER_COLOR_MODE::COLOR_FROM_SINGLE);
        renderWidget_->addPointCloud(newPcd, false);

        points_raw.clear();

        for (int i = 0; i < points_raw_->points.size(); i++)
        {
            Vector3d p;
            p[0] = points_raw_->points[i].x;
            p[1] = points_raw_->points[i].y;
            p[2] = points_raw_->points[i].z;
            points_raw.push_back(p);
        }

        if (file_kinds_flag == 0)
        {
            bool ok;
            QString text = QInputDialog::getText(this, tr("轨道中线起点里程"), tr("请输入轨道中线起点里程："), QLineEdit::Normal, QString::number(0), &ok);
            if (ok)
            {
                referenceCenterID = int(text.toDouble()) / 1000;
                centerPtStartDistance = fmod(text.toDouble(), 1000);
                stakeID_distance_2.clear();
                Vector3d stakeIdDistance;
                stakeIdDistance[0] = referenceCenterID;
                stakeIdDistance[1] = centerPtStartDistance;
                stakeIdDistance[2] = 0;
                stakeID_distance_2.push_back(stakeIdDistance);
                double dis1 = 0;
                for (int i = 1; i < points_raw.size(); i++)
                {
                    stakeIdDistance[0] = int(text.toDouble() + 0.01 * i) / 1000;
                    stakeIdDistance[1] = fmod((text.toDouble() + 0.01 * i), 1000);
                    stakeIdDistance[2] = 0;
                    stakeID_distance_2.push_back(stakeIdDistance);
                }
            }
            else
            {
                ui->centerPtFileAddress->clear();
                return;
            }
        }

        stakeID_distance.clear();
        stakeID_distance = stakeID_distance_2;

        vector<Vector3d> centerPoints_local;
        centerPoints_local.push_back(points_raw[0]);
        double dis = 0;
        double sum_dis = 0;
        int count = 0;
        for (int i = 1; i < points_raw.size(); i = i + 1)
        {
            count++;
            centerPoints_local.push_back(points_raw[i]);//左轨桩点
        }
        points_raw.clear();
        centerPoints.clear();
        centerPointNormal.clear();
        centerPointNormal_left.clear();
        centerPointNormal_right.clear();

        vector<Eigen::Vector3d> points;
        for (int i = 0; i < centerPoints_local.size(); ++i)
        {
            Eigen::Vector3d point_coordinate;
            point_coordinate[0] = centerPoints_local[i][0];
            point_coordinate[1] = centerPoints_local[i][1];
            point_coordinate[2] = centerPoints_local[i][2];
            points.push_back(point_coordinate);
        }
        centerPoints_local.clear();


        Vector3d centerPtNormal;
        Vector3d centerPtNormal_left;
        Vector3d centerPtNormal_right;


        for (int i = 0; i < 100; i++)
        {
            QVector3D point_coordinate;

            point_coordinate[0] = points[i][0];
            point_coordinate[1] = points[i][1];
            point_coordinate[2] = points[i][2];

            centerPoints.push_back(point_coordinate);
            centerPtNormal[0] = -(points[100][0] - points[0][0]);
            centerPtNormal[1] = -(points[100][1] - points[0][1]);
            centerPtNormal[2] = 0;
            centerPtNormal_left[0] = centerPtNormal[1];
            centerPtNormal_left[1] = -centerPtNormal[0];
            centerPtNormal_left[2] = 0;
            centerPtNormal_right[0] = -centerPtNormal[1];
            centerPtNormal_right[1] = centerPtNormal[0];
            centerPtNormal_right[2] = 0;

            centerPointNormal.push_back(centerPtNormal);
            centerPointNormal_left.push_back(centerPtNormal_left);
            centerPointNormal_right.push_back(centerPtNormal_right);
        }

        for (int i = 100; i < points.size(); ++i)
        {
            QVector3D point_coordinate;

            point_coordinate[0] = points[i][0];
            point_coordinate[1] = points[i][1];
            point_coordinate[2] = points[i][2];

            centerPoints.push_back(point_coordinate);
            centerPtNormal[0] = -(points[i][0] - points[i - 100][0]);
            centerPtNormal[1] = -(points[i][1] - points[i - 100][1]);
            centerPtNormal[2] = 0;
            centerPtNormal_left[0] = centerPtNormal[1];
            centerPtNormal_left[1] = -centerPtNormal[0];
            centerPtNormal_left[2] = 0;
            centerPtNormal_right[0] = -centerPtNormal[1];
            centerPtNormal_right[1] = centerPtNormal[0];
            centerPtNormal_right[2] = 0;

            centerPointNormal.push_back(centerPtNormal);
            centerPointNormal_left.push_back(centerPtNormal_left);
            centerPointNormal_right.push_back(centerPtNormal_right);
        }
    }

    int stakeID_distance_2_num = stakeID_distance_2.size();
    ui->distance->setText(QString::number(int(stakeID_distance_2[0][0] * 1000 + stakeID_distance_2[0][1])));
    emit distance_setText(QString::number(int(stakeID_distance_2[0][0] * 1000 + stakeID_distance_2[0][1])));
    ui->sectionStep_2->setText(QString::number(int(stakeID_distance_2[stakeID_distance_2_num - 1][0] * 1000 + stakeID_distance_2[stakeID_distance_2_num - 1][1])));
	emit sectionStep_2_setText(QString::number(int(stakeID_distance_2[stakeID_distance_2_num - 1][0] * 1000 + stakeID_distance_2[stakeID_distance_2_num - 1][1])));
}

void trainStation_::inputStakePoint()
{
    stakeID.clear();

    QString fileName = QFileDialog::getOpenFileName(
        this, tr("open"),         // 指定弹窗标题
        "./Data/",                        // 指定文件路径
        tr("*.txt"));                     // 指定读取的文件类型
    if (fileName.isEmpty()) return;
    ui->stakePtFileAddress->setText(fileName);

    ui->sectionStep->clear();
	emit sectionStep_clear();

    ui->distance->clear();
	emit distance_clear();

    ui->sectionStep_2->clear();
	emit sectionStep_2_clear();

    ui->sectionLong->clear();
    emit sectionLong_clear();
    ui->sectionLong_2->clear();
    emit sectionLong_2_clear();

    std::string f = fileName.toStdString();
    ifstream inf;     //用ifstream类定义输入对象
    string line, s;
    inf.open(f);  //注意输出流要先打开文件！！！
    while (getline(inf, line)) //获取一行内容
    {
        istringstream stream(line);
        Vector3d stakeId;
        int i = 0;
        while (stream >> s)
        {
            double id = stod(s);
            stakeId[i] = id;
            i++;
        }
        stakeID.push_back(stakeId);
    }
    inf.close();
}

vector<QVector3D> trainStation_::generateSingleSection(int i,double sectionLong, double sectionLong2)
{
    Vector6d p_n;
    Eigen::Vector3d n;
    Eigen::Vector3d n_left;
    Eigen::Vector3d n_right;
    p_n[0] = centerPoints[i][0];
    p_n[1] = centerPoints[i][1];
    p_n[2] = centerPoints[i][2];
    p_n[3] = centerPointNormal[i][0];
    p_n[4] = centerPointNormal[i][1];
    p_n[5] = centerPointNormal[i][2];
    n[0] = centerPointNormal[i][0];
    n[1] = centerPointNormal[i][1];
    n[2] = centerPointNormal[i][2];
    n_left = centerPointNormal_left[i];
    n_right = centerPointNormal_right[i];
	
    double k = -centerPointNormal[i][0] / (centerPointNormal[i][1] + 0.000000000000000001);
    double x01 = centerPoints[i][0];
    double y01 = centerPoints[i][1];
    double b1 = y01 - k * x01;
    double x02 = 0, y02 = 0;

    x02 = x01 + sectionWidth * centerPointNormal[i][0]/sqrt(centerPointNormal[i][0]* centerPointNormal[i][0]+ centerPointNormal[i][1] * centerPointNormal[i][1]);
    y02 = y01 + sectionWidth * centerPointNormal[i][1] / sqrt(centerPointNormal[i][0] * centerPointNormal[i][0] + centerPointNormal[i][1] * centerPointNormal[i][1]);

    double b2 = y02 - k * x02;
  
    double k_cross = centerPointNormal[i][1] / (centerPointNormal[i][0] + 0.000000000000000001);
    double b_cross = y01 - k_cross * x01;
    double b_sectionLong_right = b_cross + sectionLong2 * sqrt(centerPointNormal[i][0] * centerPointNormal[i][0] + centerPointNormal[i][1] * centerPointNormal[i][1]) / (centerPointNormal[i][0] + 0.000000000000000001);
    double b_sectionLong_left = b_cross - sectionLong * sqrt(centerPointNormal[i][0] * centerPointNormal[i][0] + centerPointNormal[i][1] * centerPointNormal[i][1]) / (centerPointNormal[i][0] + 0.000000000000000001);

    vector<QVector3D> points;

    for (int j = 0; j < mycloud.cloud->points.size(); j++)
    {
        double x = mycloud.cloud->points.at(j).x;
        double y = mycloud.cloud->points.at(j).y;
        double d1 = k * x - y + b1;
        double d2 = k * x - y + b2;
        double d3 = k_cross * x - y + b_sectionLong_right;
        double d4 = k_cross * x - y + b_sectionLong_left;
        if (d1 * d2 < 0 && d3 * d4 < 0)
        {
            QVector3D p;

            p[0] = mycloud.cloud->points.at(j).x;
            p[1] = mycloud.cloud->points.at(j).y;
            p[2] = mycloud.cloud->points.at(j).z;
            points.push_back(p);
        }
    }
    return points;
}

void trainStation_::generateSection()
{
    mDialog = new QProgressDialog(this);
    emit processing();

    if (centerPoints.size() < 1)
        return;

    //if (ui->distance->text() != NULL)
    //    distance = (ui->distance->text()).toDouble();//起点里程
    //if (ui->sectionStep_2->text() != NULL)
    //    distance_end = (ui->sectionStep_2->text()).toDouble();//终点里程
    //if (ui->sectionStep->text() != NULL)
    //    step = (ui->sectionStep->text()).toDouble();//横断面间隔距离
    //if (ui->sectionLong->text() != NULL)
    //    sectionLong = (ui->sectionLong->text()).toDouble();//横断面长度(左)
    //if (ui->sectionLong_2->text() != NULL)
    //    sectionLong2 = (ui->sectionLong_2->text()).toDouble();//横断面长度(右)
    //if (ui->sectionWidth != NULL)
    //    sectionWidth = (ui->sectionWidth->text()).toDouble();//横断面厚度

    int num = 0;
    num = centerPoints.size();

    int startPt_ = 0, endPt_ = 0, step_ = 0;
    if (ui->sectionStep->text() != NULL)
    {
        int section_refID = 0;
        double diff0 = abs((stakeID_distance[0][0] * 1000 + stakeID_distance[0][1]) - (distance));
        for (int i = 0; i < stakeID_distance.size(); i++)
        {
            double diff = abs((stakeID_distance[i][0] * 1000 + stakeID_distance[i][1]) - (distance));
            if (diff < diff0)
            {
                section_refID = i;
                diff0 = diff;
            }
        }

        int section_refID_end = 0;
        diff0 = abs((stakeID_distance[0][0] * 1000 + stakeID_distance[0][1]) - (distance_end));
        for (int i = 0; i < stakeID_distance.size(); i++)
        {
            double diff = abs((stakeID_distance[i][0] * 1000 + stakeID_distance[i][1]) - (distance_end));
            if (diff < diff0)
            {
                section_refID_end = i;
                diff0 = diff;
            }
        }

        startPt_ = section_refID;
        endPt_ = section_refID_end;
        step_ = step*100;
    }

    if (ui->stakePtFileAddress->text() != NULL)
    {
        startPt_ = 0;
        endPt_ = stakeID.size();
        step_ = 1;
    }

    Vector3d section_stakeID;
    int count = 0;
    for (int j = startPt_; j < endPt_; j = j + step_)
    {
        count++;
        int i = 0;
        int flag = 0;
        double left = 0, right = 0;
        if (ui->sectionStep->text() != NULL)
        {
            i = j;
            left = sectionLong;
            right = sectionLong2;
            flag = (j - startPt_) / step_ + 1;
            section_stakeID[0] = stakeID_distance[i][0];
            section_stakeID[1] = stakeID_distance[i][1];
            section_stakeID[2] = 0;
            stakeID_distance_section.push_back(section_stakeID);
        }
        if (ui->stakePtFileAddress->text() != NULL)
        {
            i = (stakeID[j - startPt_][0]- referenceCenterID*1000- centerPtStartDistance)*100;
            left = stakeID[j - startPt_][1];//横断面长度(左)
            right = stakeID[j - startPt_][2];//横断面长度(右)
            flag = j - startPt_ + 1;
            section_stakeID[0] = stakeID_distance[i][0];
            section_stakeID[1] = stakeID_distance[i][1];
            section_stakeID[2] = 0;
            stakeID_distance_section.push_back(section_stakeID);
        }
		Vector6d p_n;
		Eigen::Vector3d n;
		Eigen::Vector3d n_left;
		Eigen::Vector3d n_right;
		p_n[0] = centerPoints[i][0];
		p_n[1] = centerPoints[i][1];
		p_n[2] = centerPoints[i][2];
		p_n[3] = centerPointNormal[i][0];
		p_n[4] = centerPointNormal[i][1];
		p_n[5] = centerPointNormal[i][2];
		n[0] = centerPointNormal[i][0];
		n[1] = centerPointNormal[i][1];
		n[2] = centerPointNormal[i][2];
		n_left = centerPointNormal_left[i];
		n_right = centerPointNormal_right[i];
		sectionNormal_.push_back(p_n);
		sectionNormal.push_back(n);
		sectionNormal_left.push_back(n_left);
		sectionNormal_right.push_back(n_right);
        section_Index.push_back(i);
    }

    mycloud_vec.resize(count);
    kdtree_vec.resize(count);
	mycloud_section.resize(count);

//#pragma omp parallel for
    for (int j = startPt_; j < endPt_; j = j + step_)
    {
        int i = 0;
        int flag = 0;
        double left = 0, right = 0;
        if (ui->sectionStep->text() != NULL)
        {
            i = j;
            left = sectionLong;
            right = sectionLong2;
            flag = (j - startPt_)/step_+1;
        }
        if (ui->stakePtFileAddress->text() != NULL)
        {
            i = (stakeID[j - startPt_][0] - referenceCenterID * 1000 - centerPtStartDistance)*100;
            left = stakeID[j - startPt_][1];//横断面长度(左)
            right = stakeID[j - startPt_][2];//横断面长度(右)
            flag = j - startPt_ + 1;
        }
        vector<QVector3D> points;
        points = generateSingleSection(i, left, right);
        MyCloudPtr newPcd;
        newPcd.reset(new MyCloud);
        pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);

        for (int k = 0; k < points.size(); k++)
        {
            PointT P;
            P.x = points[k][0];
            P.y = points[k][1];
            P.z = points[k][2];
            newPcd->cloud->points.push_back(P);
        }
        
        XG::modularFunction mfn;
        mfn.downSample(*newPcd->cloud, 0.01);


        newPcd->fileBaseName = to_string(flag);
		pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_center(new pcl::PointCloud<pcl::PointXYZ>);
		cloud_center->width = newPcd->cloud->size();
		cloud_center->height = 1;
		cloud_center->resize(newPcd->cloud->size());

		for (long i = 0; i < newPcd->cloud->size(); i++)
		{
			cloud_center->points[i].x = newPcd->cloud->points.at(i).x;
			cloud_center->points[i].y = newPcd->cloud->points.at(i).y;
			cloud_center->points[i].z = newPcd->cloud->points.at(i).z;
		}
       
        mycloud_vec[flag-1] = newPcd;
        pcl::copyPointCloud(*newPcd->cloud, *cloud);
        kdtree.setInputCloud(cloud);        //设置搜索空间
        kdtree_vec[flag-1]=kdtree;
        mycloud_section[flag-1]=cloud_center;
    }

    int sections_num = 0;
    for (int i = 0; i < mycloud_vec.size(); i++)
    {
        if ((i + 1) % 15 == 0)
        {
            QString crossCloudName = tr("section") + QString::number((i + 1) -15+1)+ tr("-")+QString::number((i + 1));
            ui->comboBox_3->addItem(crossCloudName);
            emit comboBox_3_addItem(crossCloudName);
            sections_num++;
        }
    }
    if ((mycloud_vec.size() - sections_num * 15) != 0)
    {
		QString crossCloudName = tr("section") + QString::number(sections_num * 15 + 1) + tr("-") + QString::number(mycloud_vec.size());
		ui->comboBox_3->addItem(crossCloudName);
        emit comboBox_3_addItem(crossCloudName);
    }
	
    addPoints();
    QMessageBox::information(NULL, "", "横断面截取完成，共"+ QString::number(mycloud_vec.size())+"个");
	
    addLabel();
    /*sort_by_distance();*/
    QString desktop_path = QStandardPaths::writableLocation(QStandardPaths::DesktopLocation);//获取桌面路径
    QString folderPath = desktop_path + QDir::separator() + "SectionResults_Files" + 
        QDir::separator() + "SectionsProject_File_RealTime"+ QDir::separator() + "sectionPts_Files";
    QDir folderDir(folderPath);
    if (folderDir.exists()) {
        qDebug() << "文件夹已存在：" << folderPath;
        clearFolder1(folderPath);
        qDebug() << "文件夹内容已清空。";
    }
    else {
        // 创建文件夹
        if (folderDir.mkpath(folderPath)) {
            qDebug() << "文件夹创建成功：" << folderPath;
        }
        else {
            qWarning() << "无法创建文件夹：" << folderPath;
        }
    }

    for (int i = 0; i < mycloud_vec.size(); i++)
    {
        QString excel_path_ = folderPath + "/"+ QString::number(i+1)+".txt";//设置文件路径、名、格式
        ofstream out_section;
        out_section.open(excel_path_.toStdString());
        for (int j = 0; j < mycloud_vec[i]->cloud->size(); j++)
        {
            out_section << setw(20) << setiosflags(ios::fixed) << setprecision(4) << mycloud_section[i]->points[j].x+mycloud.offset.x()
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << mycloud_section[i]->points[j].y + mycloud.offset.y()
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << mycloud_section[i]->points[j].z + mycloud.offset.z()
                << endl;
        }
        out_section.close();
    }

    QString folderPath2 = desktop_path + QDir::separator() + "SectionResults_Files" +
        QDir::separator() + "SectionsProject_File_RealTime" + QDir::separator() + "sectionKeyPts_Files";
    QDir folderDir2(folderPath2);
    if (folderDir2.exists()) {
        qDebug() << "文件夹已存在：" << folderPath2;
        clearFolder1(folderPath2);
        qDebug() << "文件夹内容已清空。";
    }
    else {
        // 创建文件夹
        if (folderDir2.mkpath(folderPath2)) {
            qDebug() << "文件夹创建成功：" << folderPath2;
        }
        else {
            qWarning() << "无法创建文件夹：" << folderPath2;
        }
    }

    for (int i = 0; i < mycloud_vec.size(); i++)
    {
        QString excel_path_2 = folderPath2 + "/" + QString::number(i + 1) + ".txt";//设置文件路径、名、格式
        ofstream out_section2;
        out_section2.open(excel_path_2.toStdString());
        int keyNum = label_vec_sec[i].size();
        for (int j = 0; j < keyNum; j++)
        {
            out_section2
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << label_vec_sec[i][j].point_3D[0] + mycloud.offset.x()
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << label_vec_sec[i][j].point_3D[1] + mycloud.offset.y()
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << label_vec_sec[i][j].point_3D[2] + mycloud.offset.z()
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << label_vec_sec[i][j].pos[0]
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << label_vec_sec[i][j].pos[1]
                << setw(20) << setiosflags(ios::fixed) << setprecision(0) << label_vec_sec[i][j].label_index
                << setw(20) << label_vec_sec[i][j].label_text.toStdString()
                << endl;
        }
        out_section2.close();
    }

    QString folderPath3 = desktop_path + QDir::separator() + "SectionResults_Files" +
        QDir::separator() + "SectionsProject_File_RealTime" + QDir::separator() + "sectionCenterPts_Files";
    QDir folderDir3(folderPath3);
    if (folderDir3.exists()) {
        qDebug() << "文件夹已存在：" << folderPath3;
        clearFolder1(folderPath3);
        qDebug() << "文件夹内容已清空。";
    }
    else {
        // 创建文件夹
        if (folderDir3.mkpath(folderPath3)) {
            qDebug() << "文件夹创建成功：" << folderPath3;
        }
        else {
            qWarning() << "无法创建文件夹：" << folderPath3;
        }
    }

    QString excel_path_3 = folderPath3 + "/sectionCenterPts.txt";//设置文件路径、名、格式
    ofstream out_section3;
    out_section3.open(excel_path_3.toStdString());
    for (int i = 0; i < mycloud_vec.size(); i++)
    {
        out_section3
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << stakeID_distance_section[i][0] * 1000 + stakeID_distance_section[i][1]
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << sectionNormal_[i][0] + mycloud.offset.x()
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << sectionNormal_[i][1] + mycloud.offset.y()
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << sectionNormal_[i][2] + mycloud.offset.z()
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << sectionNormal_[i][3]
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << sectionNormal_[i][4]
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << sectionNormal_[i][5]
            << endl;
    }
    out_section3.close();
    onCanceled();
}

void trainStation_::doSelectedSections()//处理批量点云
{
    if (ui->comboBox_3->count() == 0)
        return;
    renderWidget_->removeAllShapes();
    emit deleteSectionClouds();//发出一批横断面已处理完成的信号,更新dataTree

    int start_index = 0, end_index = 0;
    int CrossCloudIndex = ui->comboBox_3->currentIndex();
    if ((CrossCloudIndex + 1) * 15 < mycloud_vec.size())
    {
        start_index = CrossCloudIndex * 15;
        end_index = start_index + 15;
    }
    else
    {
        start_index = CrossCloudIndex * 15;
        end_index = mycloud_vec.size();
    }


    if (Num_draw > 0)
    {
        emit emitNumDraw(Num_draw);
    }

    Num_draw = 0;
    for (int i = start_index; i < end_index; i++)
    {
        Num_draw += 1;
        drawCrossClouds(mycloud_vec[i], sectionKeyCloud_vec[i], sectionNormal[i]);
        float R = 0.2;
        int m = i * 10000;
        for (int k = 0; k < sectionKeyCloud_vec[i].points.size(); k++)
        {
            drawCircle(sectionKeyCloud_vec[i].points[k], R, m + k);
        }
    }
}

void trainStation_::read_img() 
{
    QString filePath = QFileDialog::getOpenFileName(
        this, tr("open"),         // 指定弹窗标题
        "./Data/",                        // 指定文件路径
        tr("*.tif"));                     // 指定读取的文件类型
    std::string f = filePath.toStdString();

    if (filePath.isEmpty()) return;

    GDALAllRegister();
    // Open the TIFF file
    const char* imagePath = f.c_str();
    this->dialog = new show_img(filePath);
    this->dialog->hasImg = true;

 /*   pcl::PointCloud<pcl::PointXYZ> pc;
    pcl::PointXYZ p(mycloud.cloud->points[10000].x, mycloud.cloud->points[10000].y, mycloud.cloud->points[10000].z);
    pc.points.push_back(p);*/

    //renderWidget_->addPoints(pc.makeShared(),"1",255,128,51,10);
    //dialog->drawEmptyRectAt(p.x + mycloud.offset.x(), p.y + mycloud.offset.y(), 100,100);
    this->dialog->show();

}



bool cmp_1(label_points a, label_points b)
{
    return a.pos[0] < b.pos[0];
}

bool cmp_2(label_points a, label_points b)
{
    return a.pos[1] < b.pos[1];
}

void trainStation_::sort_by_distance()
{
    std::vector<vector<label_points>> label_vec_sec_;
    vector<label_points> la_pt;
    for (int i = 0; i < label_vec_sec.size(); i++)
    {
        la_pt = label_vec_sec[i];
        sort(la_pt.begin(), la_pt.end(), cmp_2);
        label_vec_sec_.push_back(la_pt);
        la_pt.clear();
    }
    label_vec_sec.clear();
    label_vec_sec = label_vec_sec_;
}
/************/
 
void trainStation_::addPoints()
{
    //if ()
    {
        for (int i = 0; i < mycloud_vec.size(); i++)
        {
            mycloud_vec[i]->hasPCAnormal = true;
            mycloud_vec[i]->sectionNormal = sectionNormal[i];
            //drawCrossClouds(mycloud_vec[i], sectionNormal[i], i);
        }
    }

}

void trainStation_::computeKeyPoints()
{
    //vector<vector<key_point>> key_pt_v(mycloud_section.size());
    //for (int i = 0; i < mycloud_section.size(); i++)
    //{
    //    Eigen::Vector3f ct, normal;
    //    ct <<static_cast<float>(sectionNormal_[i](0, 0)), static_cast<float>(sectionNormal_[i](1, 0)), static_cast<float>(sectionNormal_[i](2, 0));
    //    normal << static_cast<float>(sectionNormal_[i](3, 0)), static_cast<float>(sectionNormal_[i](4, 0)), static_cast<float>(sectionNormal_[i](5, 0));
    //    getKeyPointsFromProfile(*mycloud_section[i], ct, normal, key_pt_v[i]);
    //}

    //Nsigma = (ui->lineEdit->text()).toFloat();
    //curvature_threshold= (ui->lineEdit_2->text()).toFloat();
}


void trainStation_::getKeyPointsFromProfile(pcl::PointCloud<pcl::PointXYZ>& cloud, Eigen::Vector3f & center_pt, Eigen::Vector3f & normal, vector<key_point> & key_pt, pcl::PointCloud<pcl::PointXYZ> & keyCloud)
{
    

    XG::modularFunction mfn;
    
    pcl::PointCloud<pcl::PointXYZ>::Ptr input_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    
    pcl::copyPointCloud(cloud, *input_cloud);
   
    



    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree_cloud_(new pcl::search::KdTree<pcl::PointXYZ>);
    tree_cloud_->setInputCloud(cloud.makeShared());


    pcl::PointXYZ pmin, pmax;
    float dis = pcl::getMaxSegment(*input_cloud, pmin, pmax);

  
    pcl::PointXYZ centerPt;
    centerPt.x = center_pt(0), centerPt.y = center_pt(1), centerPt.z = center_pt(2);
    
   
    if (centerPt.z == 0)
    {

        pcl::PointCloud<pcl::PointXYZ>  input_cloud_2d;
        pcl::copyPointCloud(cloud, input_cloud_2d);
        mfn.transform3dT2d(input_cloud_2d);

        pcl::search::KdTree<pcl::PointXYZ> tree_cloud_2d;
        tree_cloud_2d.setInputCloud(input_cloud_2d.makeShared());

        vector<int> idxx;
        vector<float> sqtt;

        tree_cloud_2d.radiusSearch(centerPt, 0.1, idxx, sqtt);

        float minZ = 1000000;
        bool run = false;
        for (int i = 0; i < idxx.size(); i++)
        {
            if (input_cloud->points[idxx[i]].z < minZ)
            {
                minZ = input_cloud->points[idxx[i]].z;
                run = true;
            }
        }
        if (run)
        {
            centerPt.z = minZ;
        }
    }

   

    Eigen::Vector3f ref_direction;
    ref_direction << 1, 0, 0;
    if (ref_direction.dot(normal) < 0)
        ref_direction << -1, 0, 0;
    
    float ang = pcl::getAngle3D(normal, ref_direction, true);
   
    Eigen::Vector4f ptc;
    pcl::compute3DCentroid(*input_cloud, ptc);

    
    
    float ang1, ang2, d1, d2;
    ang1 = ang;
    ang2 = -1 * ang;

    d1 = calculatePointCloud(input_cloud, ptc, ang1, centerPt);
    d2 = calculatePointCloud(input_cloud, ptc, ang2, centerPt);

    if (abs(d1 - dis) < abs(d2 - dis))
    {
        ang = ang1;
    }
    else
    {
        ang = ang2;
    }


    for (int i = 0; i < input_cloud->points.size(); i++)
    {
        input_cloud->points[i].x = input_cloud->points[i].x - ptc(0);
        input_cloud->points[i].y = input_cloud->points[i].y - ptc(1);
        input_cloud->points[i].z = input_cloud->points[i].z - ptc(2);


    }
    centerPt.x = centerPt.x - ptc(0);
    centerPt.y = centerPt.y - ptc(1);
    centerPt.z = centerPt.z - ptc(2);

    mfn.rotateClouds(*input_cloud, ang);//转到YOZ平面
    
    mfn.rotatePoint(centerPt, ang);//转到YOZ平面

    for (int i = 0; i < input_cloud->points.size(); i++)
    {
        input_cloud->points[i].x = centerPt.x;

    }

   // pcl::io::savePCDFileBinary("C:\\Users\\Ge Xuming\\Desktop\\a1.pcd", *input_cloud);
    

     vector<pcl::PointCloud<pcl::PointXYZ>> cloud_in_grid_Y;
     mfn.toGrid_by_axis_Y(*input_cloud, 0.02, cloud_in_grid_Y);


     pcl::PointCloud<pcl::PointXYZ> endCloud;

    for (int i = 0; i < cloud_in_grid_Y.size(); i++)
    {
        if (cloud_in_grid_Y[i].points.size() > 0)
        {
            Eigen::Vector4f ct;
            pcl::compute3DCentroid(cloud_in_grid_Y[i], ct);

            pcl::PointXYZ pt;
            pt.x = ct(0), pt.y = ct(1), pt.z = ct(2);

            if (cloud_in_grid_Y[i].points.size() > 1)
            {
                pt.z = mfn.getMinZ(cloud_in_grid_Y[i]);
            }

                
            endCloud.points.emplace_back(pt);
        }

    } 
  
    //pcl::io::savePCDFileBinary("C:\\Users\\Ge Xuming\\Desktop\\a3.pcd", endCloud);

    if (Nsigma > 0)
    {
        mfn.ourlierRemove(endCloud, 6, Nsigma);
    }
    pcl::copyPointCloud(endCloud, *input_cloud);


    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree_raw(new pcl::search::KdTree<pcl::PointXYZ>);
    tree_raw->setInputCloud(input_cloud);

    
    input_cloud->points.emplace_back(centerPt);
    

   
    
    vector<int> idx_raw;
    vector<float> sqt_raw;
      
    tree_raw->radiusSearch(centerPt, 3, idx_raw, sqt_raw);

    if (idx_raw.size() == 0)
    {
        return;
    }
   
    pcl::PointCloud<pcl::PointXYZ>::Ptr input_cloud_subraw(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr input_cloud_subraw_cp(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr input_cloud_subraw_2d(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::copyPointCloud(*input_cloud, idx_raw, *input_cloud_subraw);
    pcl::copyPointCloud(*input_cloud_subraw, *input_cloud_subraw_2d);
    pcl::copyPointCloud(*input_cloud_subraw, *input_cloud_subraw_cp);
    mfn.transform3dT2d(*input_cloud_subraw_2d);
    // 提取轨点
    // 提取四个最高点
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree_2d(new pcl::search::KdTree<pcl::PointXYZ>);
    tree_2d->setInputCloud(input_cloud_subraw_2d);
    
    pcl::PointCloud<pcl::PointXYZ>::Ptr output_cloud_1(new pcl::PointCloud<pcl::PointXYZ>);
    
    
    


    
    while (1)
    {    
        pcl::PointXYZ pt2;
        int k2;

        mfn.getMaxZPoints_single(*input_cloud_subraw, pt2, k2);
        output_cloud_1->points.emplace_back(pt2);

        if (output_cloud_1->points.size() > 3)
            break;

        pt2.z = 0;
        vector<int> idx_2;
        vector<float> sqt_2;
        tree_2d->radiusSearch(pt2, 0.5, idx_2, sqt_2);
        for (int p = 0; p < idx_2.size(); p++)
        {
            input_cloud_subraw->points[idx_2[p]].z = 0;
        }
    }
   // pcl::io::savePCDFileBinary("C:\\Users\\Ge Xuming\\Desktop\\a1.pcd", *output_cloud_1);

    pcl::PointCloud<pcl::PointXYZ>::Ptr output_cloud_3(new pcl::PointCloud<pcl::PointXYZ>);
    //constexpr float min_scale = 0.01f;
    //constexpr int n_octaves = 6;
    //constexpr int n_scales_per_octave = 4;
    //constexpr float min_contrast = 0.01f;
    //pcl::SIFTKeypoint<pcl::PointXYZ, pcl::PointWithScale> sift;
    //pcl::PointCloud<pcl::PointWithScale> result;
    // 
    //sift.setSearchMethod(tree_raw);
    //sift.setScales(min_scale, n_octaves, n_scales_per_octave);
    //sift.setMinimumContrast(min_contrast);
    //sift.setInputCloud(input_cloud_subraw_cp);
    //sift.compute(result);
    //pcl::copyPointCloud(result, *output_cloud_3);
    //pcl::io::savePCDFileBinary("C:\\Users\\Ge Xuming\\Desktop\\a2.pcd", *output_cloud_3);

    input_cloud_subraw->points.resize(0);
    //result.points.resize(0);
    // 其他
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_gird(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::copyPointCloud(endCloud, *cloud_gird);
    
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree_grid(new  pcl::search::KdTree<pcl::PointXYZ>);
    tree_grid->setInputCloud(cloud_gird);
    vector<float> cur(cloud_gird->points.size(),0);


    pcl::PointCloud<pcl::PointXYZ>::Ptr output_cloud_2(new pcl::PointCloud<pcl::PointXYZ>);

    if (curvature_threshold > 0)
    {

   

#pragma omp parallel for
      for (int i = 0; i < cloud_gird->points.size(); i++)
      {
         
        vector<int> idx(4);
        vector<float> sqt(4);

        tree_grid->nearestKSearch(cloud_gird->points[i], 4, idx, sqt);
        Eigen::Vector3f q1, q2, q3;
        Eigen::Vector3f vx, vy;
        q1 << cloud_gird->points[idx[1]].x - cloud_gird->points[idx[0]].x, cloud_gird->points[idx[1]].y - cloud_gird->points[idx[0]].y, cloud_gird->points[idx[1]].z - cloud_gird->points[idx[0]].z;
        q2 << cloud_gird->points[idx[2]].x - cloud_gird->points[idx[0]].x, cloud_gird->points[idx[2]].y - cloud_gird->points[idx[0]].y, cloud_gird->points[idx[2]].z - cloud_gird->points[idx[0]].z;
        bool run = true;
        if (q1.dot(q2) > 0)
        {
            q3 << cloud_gird->points[idx[3]].x - cloud_gird->points[idx[0]].x, cloud_gird->points[idx[3]].y - cloud_gird->points[idx[0]].y, cloud_gird->points[idx[3]].z - cloud_gird->points[idx[0]].z;
            if (q1.dot(q3) < 0)
            {
                vx << cloud_gird->points[idx[1]].y, cloud_gird->points[idx[0]].y, cloud_gird->points[idx[3]].y;
                vy << cloud_gird->points[idx[1]].z, cloud_gird->points[idx[0]].z, cloud_gird->points[idx[3]].z;
            }
            else
            {
                run = false;
            }
        }
        else
        {
            vx << cloud_gird->points[idx[1]].y, cloud_gird->points[idx[0]].y, cloud_gird->points[idx[2]].y;
            vy << cloud_gird->points[idx[1]].z, cloud_gird->points[idx[0]].z, cloud_gird->points[idx[2]].z;

        }

        if (run)
        {
            //cur.emplace_back(mfn.getCurvature(vx, vy));
           // cerr << mfn.getCurvature(vx, vy) << endl;
            cur[i] = mfn.getCurvature(vx, vy);
        }
        /*else
        {
            cur.emplace_back(NAN);
        }*/
      }

   /* pcl::PointCloud<pcl::PointXYZI> cloudIntensity;
    pcl::copyPointCloud(*cloud_gird, cloudIntensity);
    for (int i = 0; i < cloudIntensity.points.size(); i++)
    {
        cloudIntensity[i].intensity = cur[i];
    }*/

    //pcl::io::savePCDFileBinary("C:\\Users\\Ge Xuming\\Desktop\\a2.pcd", cloudIntensity);
    //pcl::io::savePCDFileBinary("C:\\Users\\Ge Xuming\\Desktop\\a3.pcd", *output_cloud_1);
       pcl::search::KdTree<pcl::PointXYZ>::Ptr tree_gridg(new  pcl::search::KdTree<pcl::PointXYZ>);
       tree_gridg->setInputCloud(cloud_gird);

      
      for (int i = 0; i < cloud_gird->points.size(); i++)
      {
         
        if (abs(cur[i]) >= curvature_threshold)
        {
            pcl::PointXYZ pt;
            pt.x = cloud_gird->points[i].x;
            pt.y = cloud_gird->points[i].y;
            pt.z = cloud_gird->points[i].z;

            
             int s = 0;
            for (int j = 0; j < output_cloud_1->points.size(); j++)
            {
                if (pcl::euclideanDistance(output_cloud_1->points[j], pt)> 0.1)
                {
                    s += 1;
                }
                else
                {
                    break;
                }
            }
            if (s == output_cloud_1->points.size())
            {
                vector<int> idxr;
                vector<float> sqrr;
                tree_gridg->radiusSearch(pt, 1, idxr, sqrr);

                if (idxr.size() > 3)
                {
                    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_inn(new pcl::PointCloud<pcl::PointXYZ>);
                    pcl::copyPointCloud(*cloud_gird, idxr, *cloud_inn);

                    if (!mfn.isLine(*cloud_inn))
                    {
                        output_cloud_2->points.emplace_back(pt);
                    }
                }
            }
        }
                   
      }
    }
   

    pcl::PointCloud<pcl::PointXYZ> cloud_out_dp;
    {
            
        std::vector<XG::modularFunction::Points_dp>  points, outPoints;

        for (int i = 0; i < input_cloud->points.size(); i++)
        {
            XG::modularFunction::Points_dp p(input_cloud->points[i].z, input_cloud->points[i].y);
            points.emplace_back(p);
        }
        //pcl::io::savePCDFileBinaryCompressed("C:\\Users\\Ge Xuming\\Desktop\\a4.pcd", *input_cloud);
        mfn.sortPoints(points);
        mfn.douglasPeucker(points, 0.5, outPoints);
        mfn.sortPoints(outPoints);
        vector<vector<XG::modularFunction::Points_dp>> sub_points(outPoints.size() - 1);

        for (int i = 0; i < outPoints.size() - 1; i++)
        {
            std::vector<XG::modularFunction::Points_dp> start_end_pt, outPoints_inner;
            start_end_pt.emplace_back(outPoints[i]);
            start_end_pt.emplace_back(outPoints[i + 1]);
            mfn.getInnerpoints(points, start_end_pt, outPoints_inner);
            mfn.douglasPeucker(outPoints_inner, 0.2, sub_points[i]);
        }

        for (int i = 0; i < sub_points.size(); i++)
        {
            /*cerr << sub_points[i].size() << endl;*/
            for (int j = 0; j < sub_points[i].size(); j++)
            {
                outPoints.emplace_back(sub_points[i][j]);
            }
        }


        for (int i = 0; i < outPoints.size(); i++)
        {
            pcl::PointXYZ pt;
            pt.x = centerPt.x, pt.y = outPoints[i].y, pt.z = outPoints[i].x;

           /* vector<int> idxr;
            vector<float> sqrr;
            tree_gridg->radiusSearch(pt, 1, idxr, sqrr);

            if (idxr.size() > 3)
            {
                pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_inn(new pcl::PointCloud<pcl::PointXYZ>);
                pcl::copyPointCloud(*cloud_gird, idxr, *cloud_inn);

                if (!mfn.isLine(*cloud_inn))*/
                {
                    cloud_out_dp.points.emplace_back(pt);
                }
          //  }



            
        }

         //pcl::io::savePCDFileBinary("C:\\Users\\Ge Xuming\\Desktop\\a5.pcd", cloud_out_dp);

    }

    if (curvature_threshold > 0)
    {
        *output_cloud_1 += *output_cloud_2;
    }
    //*output_cloud_1 += *output_cloud_3;
    *output_cloud_1 += cloud_out_dp;

    mfn.removeRepeatPoint(*output_cloud_1);

    key_pt.resize(output_cloud_1->points.size());
    ang = -1 * ang;
    mfn.rotateClouds(*output_cloud_1, ang);
   // pcl::io::savePCDFileBinary("C:\\Users\\Ge Xuming\\Desktop\\a4.pcd", *output_cloud_1);
    for (int i = 0; i < key_pt.size(); i++)
    {
       // key_point position;
        output_cloud_1->points[i].x = output_cloud_1->points[i].x + ptc(0);
        output_cloud_1->points[i].y = output_cloud_1->points[i].y + ptc(1);
        output_cloud_1->points[i].z = output_cloud_1->points[i].z + ptc(2);
            
        pcl::copyPoint(output_cloud_1->points[i], key_pt[i].pt);
        
        vector<int> idxs(1);
        vector<float> sqts(1);

        tree_cloud_->nearestKSearch(key_pt[i].pt, 10, idxs, sqts);

        if (sqrt(sqts[9]) < 1)
        {
            keyCloud.points.emplace_back(key_pt[i].pt);

        }        
    }


     
    pcl::copyPointCloud(keyCloud, *output_cloud_1);
    vector<vector<int>> cluster_indx;
    mfn.EulerDistanceCluster(*output_cloud_1, 0.3, 1, cluster_indx);
    vector<int> idxCluster;
    for (int i = 0; i < cluster_indx.size(); i++)
    {
        if (cluster_indx[i].size() == 1)
        {
            idxCluster.emplace_back(cluster_indx[i][0]);
        }
        else
        {
            float maxZ = -FLT_MAX;
            int it = -1;
            for (int j = 0; j < cluster_indx[i].size(); j++)
            {
                if (output_cloud_1->points[cluster_indx[i][j]].z > maxZ)
                {
                    maxZ = output_cloud_1->points[cluster_indx[i][j]].z;
                    it = j;                    
                }
            }
            idxCluster.emplace_back(cluster_indx[i][it]);
        }
    }
    pcl::copyPointCloud(keyCloud, idxCluster, *output_cloud_1);

   
    pcl::copyPointCloud(*output_cloud_1, keyCloud);

  
    
   


}

void trainStation_::updatedKeyPoints()
{
    getClickPoints();
}

void trainStation_::updatedKeyPoints_(pcl::PointCloud<pcl::PointXYZRGBA>& cloud1, int kk)
{
    pcl::PointCloud<pcl::PointXYZ>::Ptr profile_cloud(new pcl::PointCloud<pcl::PointXYZ>);

    pcl::copyPointCloud(cloud1, *profile_cloud);


    pcl::search::KdTree<pcl::PointXYZ>::Ptr treeKey(new  pcl::search::KdTree<pcl::PointXYZ>);
    treeKey->setInputCloud(profile_cloud);
    float minL = FLT_MAX;
    int min_id = -1;
    for (int i = 0; i < sectionNormal_.size(); i++)
    {
        pcl::PointXYZ pt;
        pt.x = sectionNormal_[i][0];
        pt.y = sectionNormal_[i][1];
        pt.z = sectionNormal_[i][2];
        vector<int> idx(1);
        vector<float> sqt(1);
        treeKey->nearestKSearch(pt, 1, idx, sqt);

        if (sqrt(sqt[0]) < minL)
        {
            minL = sqrt(sqt[0]);
            min_id = i;
        }
    }

    //cerr << min_id << endl;

    Eigen::Vector3f center_pt;
    Eigen::Vector3f normal;
    center_pt << sectionNormal_[min_id][0], sectionNormal_[min_id][1], sectionNormal_[min_id][2];
    normal << sectionNormal[min_id][0], sectionNormal[min_id][1], sectionNormal[min_id][2];
    Nsigma = (ui->lineEdit->text()).toFloat();
    curvature_threshold = (ui->lineEdit_2->text()).toFloat();
    vector<key_point> key_pt;
    pcl::PointCloud<pcl::PointXYZ> keyCloud;
    getKeyPointsFromProfile(*profile_cloud, center_pt, normal, key_pt, keyCloud/*, Nsigma, curvature_threshold*/);
    key_pt_vec[min_id].clear();
    vector<key_point>().swap(key_pt_vec[min_id]);
    key_pt_vec[min_id] = key_pt;
    pcl::PointCloud<pcl::PointXYZRGBA> keyCloudRGBA;
    pcl::copyPointCloud(keyCloud, keyCloudRGBA);

    updatedShowKeyPoints(kk, keyCloudRGBA);
    addLabel_forKeyPointsChanges();

}

void trainStation_::addLabel_forKeyPointsChanges()
{
    feature_Points.points.resize(0);
    label_vec.clear();
    std::vector<label_points>().swap(label_vec);

    //label_vec_sec.clear();
    //std::vector<vector<label_points>>().swap(label_vec_sec);

    int index = 1;
    for (int i = 0; i < key_pt_vec.size(); i++)
    {

        if (key_pt_vec[i].size() == label_vec_sec[i].size())
        {
            for (int j = 0; j < key_pt_vec[i].size(); j++)
            {
                feature_Points.points.push_back(key_pt_vec[i][j].pt);
                label_vec.push_back(label_vec_sec[i][j]);
                index++;
            }
        }
        else 
        {
            std::vector<label_points> label_vec_v;
            for (int j = 0; j < label_vec_sec[i].size(); j++)
                label_vec_sec[i][j].label->hide();
            label_vec_sec[i].clear();
            for (int j = 0; j < key_pt_vec[i].size(); j++)
            {
                pcl::PointXYZ pt;
                pcl::PointCloud<pcl::PointXYZ> ptc;
                pt = key_pt_vec[i][j].pt;
                Eigen::Vector3f nor_cen;
                nor_cen[0] = float(sectionNormal_[i][0]);
                nor_cen[1] = float(sectionNormal_[i][1]);
                nor_cen[2] = float(sectionNormal_[i][2]);

                Eigen::Vector2f pos_;
                pos_[1] = sqrt((pt.x - nor_cen.x()) * (pt.x - nor_cen.x()) + (pt.y - nor_cen.y()) * (pt.y - nor_cen.y()));
                pos_[0] = 0;

                ptc.push_back(pt);

                label_points temp_label;
                temp_label.point_3D.x() = pt.x;
                temp_label.point_3D.y() = pt.y;
                temp_label.point_3D.z() = pt.z;
                temp_label.pos = pos_;

                Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(temp_label.point_3D);

                temp_label.label_index = index;
                index++;
                QLabel* label = new QLabel(this->renderWidget_);

                label->setAttribute(Qt::WA_TranslucentBackground, true);
                //label->move(10, 10);
                temp_label.label_text = "点_" + MyTool::toQString(std::to_string(temp_label.label_index));

                label->setText(temp_label.label_text);
                label->move(label_Pos.x(), label_Pos.y());
                QFont font("Arial", 12);
                label->setFont(font);

                temp_label.label = label;
                //temp_label.label->show();
                //temp_label.label->setVisible(true);
                label_vec.push_back(temp_label);
                label_vec_v.push_back(temp_label);

                feature_Points.push_back(pt);
            }
            label_vec_sec[i] = label_vec_v;

            for (int j = 0; j < label_vec_sec[i].size(); j++)
            {
                //label_vec_sec[index].clear
                label_vec_sec[i][j].label->show();
                Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(label_vec_sec[i][j].point_3D);
                label_vec_sec[i][j].label->move(label_Pos.x(), label_Pos.y());
            }
        }
    }

   
}

float trainStation_::calculatePointCloud(pcl::PointCloud<pcl::PointXYZ>::Ptr & input_cloud_ry, Eigen::Vector4f & ptc, float & RotateAng, pcl::PointXYZ & centerPt_ry)
{
    XG::modularFunction mfn;
    pcl::PointCloud<pcl::PointXYZ>::Ptr  input_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointXYZ centerPt;
    pcl::copyPointCloud(*input_cloud_ry, *input_cloud);
    pcl::copyPoint(centerPt_ry, centerPt);
    // ptc:: translation vector
    float ang = RotateAng;
    for (int i = 0; i < input_cloud->points.size(); i++)
    {
        input_cloud->points[i].x = input_cloud->points[i].x - ptc(0);
        input_cloud->points[i].y = input_cloud->points[i].y - ptc(1);
        input_cloud->points[i].z = input_cloud->points[i].z - ptc(2);


    }
    centerPt.x = centerPt.x - ptc(0);
    centerPt.y = centerPt.y - ptc(1);
    centerPt.z = centerPt.z - ptc(2);

    mfn.rotateClouds(*input_cloud, ang);//转到YOZ平面
    //pcl::io::savePCDFileBinary("C:\\Users\\Ge Xuming\\Desktop\\a2.pcd", *input_cloud);
    mfn.rotatePoint(centerPt, ang);//转到YOZ平面

    for (int i = 0; i < input_cloud->points.size(); i++)
    {
        input_cloud->points[i].x = centerPt.x;

    }
    //pcl::io::savePCDFileBinary("C:\\Users\\Ge Xuming\\Desktop\\a3.pcd", *input_cloud);

    pcl::PointXYZ pmax, pmin;
    pcl::getMaxSegment(*input_cloud, pmax, pmin);
    float dis = pcl::euclideanDistance(pmax, pmin);
    return dis;
}


void  trainStation_::drawCircle(pcl::PointXYZ& centerPoint, float& R, int keyPoint_id)
{
    //这里的x轴是水平的，y轴是竖直的，绘制的是一个正对用户眼睛的圆形，类似上图的角度。
    //绘制圆形相当于绘制许多三角形，半径*sin后面是弧度值，弧度值=角度值*PI/180，比如角度是1度，则弧度值=1*PI/180
    pcl::PointCloud<pcl::PointXYZ> cloud;
    pcl::PointCloud<pcl::PointXYZ> p1, p2;
    for (float z = 0; z < 360; z++)
    {
        pcl::PointXYZ pt;
        pt.x = centerPoint.x + R * (cos(pcl::deg2rad(z)));
        pt.y = centerPoint.y + R * (sin(pcl::deg2rad(z)));
        pt.z = centerPoint.z + 0.4;
       
        if (z == 45.0f  || z == 225.0f )
        {
            pcl::PointXYZ pt1;
            pt1.x = centerPoint.x + (R+0.1) * (cos(pcl::deg2rad(z)));
            pt1.y = centerPoint.y + (R+0.1) * (sin(pcl::deg2rad(z)));
            pt1.z = centerPoint.z + 0.4;
            p1.points.emplace_back(pt1);
        }
        if (z == 135.0f || z == 315.0f)
        {
            pcl::PointXYZ pt1;
            pt1.x = centerPoint.x + (R + 0.1) * (cos(pcl::deg2rad(z)));
            pt1.y = centerPoint.y + (R + 0.1) * (sin(pcl::deg2rad(z)));
            pt1.z = centerPoint.z + 0.4;
            p2.points.emplace_back(pt1);
        }

        cloud.points.push_back(pt);
    }
    QString polylineName = "circle" + QString::number(keyPoint_id);
    QString LineName1 = "circle_line_"+ QString::number(keyPoint_id)+"_1";
    QString LineName2 = "circle_line_" + QString::number(keyPoint_id)+"_2";
    renderWidget_->addLinesStrip(cloud.makeShared(), polylineName, 255, 255, 0, 1);
    renderWidget_->addLines(p1.makeShared(), LineName1, 255, 255, 0, 1);
    renderWidget_->addLines(p2.makeShared(), LineName2, 255, 255, 0, 1);
}

void trainStation_::drawCircle_temp(pcl::PointXYZ& centerPoint, float& R, QString temp_cirle)
{
    QString polylineName = "circle" + temp_cirle;
    QString LineName1 = "circle_line_" + temp_cirle + "_1";
    QString LineName2 = "circle_line_" + temp_cirle + "_2";
    //这里的x轴是水平的，y轴是竖直的，绘制的是一个正对用户眼睛的圆形，类似上图的角度。
    //绘制圆形相当于绘制许多三角形，半径*sin后面是弧度值，弧度值=角度值*PI/180，比如角度是1度，则弧度值=1*PI/180
    pcl::PointCloud<pcl::PointXYZ> cloud;
    pcl::PointCloud<pcl::PointXYZ> p1, p2;
    for (float z = 0; z < 360; z++)
    {
        pcl::PointXYZ pt;
        pt.x = centerPoint.x + R * (cos(pcl::deg2rad(z)));
        pt.y = centerPoint.y + R * (sin(pcl::deg2rad(z)));
        pt.z = centerPoint.z + 0.4;

        if (z == 45.0f || z == 225.0f)
        {
            pcl::PointXYZ pt1;
            pt1.x = centerPoint.x + (R + 0.1) * (cos(pcl::deg2rad(z)));
            pt1.y = centerPoint.y + (R + 0.1) * (sin(pcl::deg2rad(z)));
            pt1.z = centerPoint.z + 0.4;
            p1.points.emplace_back(pt1);
        }
        if (z == 135.0f || z == 315.0f)
        {
            pcl::PointXYZ pt1;
            pt1.x = centerPoint.x + (R + 0.1) * (cos(pcl::deg2rad(z)));
            pt1.y = centerPoint.y + (R + 0.1) * (sin(pcl::deg2rad(z)));
            pt1.z = centerPoint.z + 0.4;
            p2.points.emplace_back(pt1);
        }

        cloud.points.push_back(pt);
    }
    renderWidget_->removeShape(polylineName);
    renderWidget_->removeShape(LineName1);
    renderWidget_->removeShape(LineName2);

    renderWidget_->addLinesStrip(cloud.makeShared(), polylineName, 255, 255, 0, 1);
    renderWidget_->addLines(p1.makeShared(), LineName1, 255, 255, 0, 1);
    renderWidget_->addLines(p2.makeShared(), LineName2, 255, 255, 0, 1);
}

inline void extractFiguresFromStr2Vec(std::string str, std::vector<double>& vec)
{
    const char* s = str.c_str();
    const char* pstr;
    int i = 0, j = 0;
    int k;
    pstr = &s[0];

    for (i = 0; *(pstr + i) != '\0'; i++) {
        if ((*(pstr + i) >= '0') && (*(pstr + i) <= '9') || *(pstr + i) == '.')
            j++;
        else {
            if (j > 0) {
                std::string str1;
                for (k = 0; k < j; k++) {
                    str1.push_back(*(pstr + i - j + k));
                }
                vec.push_back(atof(str1.c_str()));
                j = 0;
            }
        }
    }
    if (j > 0) {
        std::string str1;
        for (k = 0; k < j; k++) {
            str1.push_back(*(pstr + i - j + k));
        }
        vec.push_back(atof(str1.c_str()));
        j = 0;
    }
}

void trainStation_::railwayAlignmentsExtract()
{
    vector<Vector3d> centerPoints_;
    QString fileName = QFileDialog::getOpenFileName(
        this, tr("open"),         // 指定弹窗标题
        "./Data/",                        // 指定文件路径
        tr("*.txt"));                     // 指定读取的文件类型

    if (fileName.isEmpty()) return;
    std::string f = fileName.toStdString();
    ifstream inf;     //用ifstream类定义输入对象
    string line, s;
    inf.open(f);  //注意输出流要先打开文件！！！
    while (getline(inf, line)) //获取一行内容
    {
        istringstream stream(line);
        int i = 0;
        vector<double> p;
        int i_num = 0;
        vector<double> vec;
        Vector3d centerPt;
        Vector3d stakeId;
        while (stream >> s)
        {
            i_num++;
            if (i_num == 1)
            {
                extractFiguresFromStr2Vec(s, vec);
                stakeId[0] = vec[0];
                stakeId[1] = vec[1];
            }
            if (i_num == 8)
            {
                double id = stod(s);
                centerPt[0] = id;
            }
            if (i_num == 9)
            {
                double id = stod(s);
                centerPt[1] = id;
            }
            if (i_num == 10)
            {
                double id = stod(s);
                centerPt[2] = id;
            }
            i++;
        }
        stakeID_distance.push_back(stakeId);
        centerPoints_.push_back(centerPt);
    }
    inf.close();
    

    emit emitTrainPoints(centerPoints_, right_train_stake);
    WidgetProgress dlg(this);
    dlg.set_timeBuff(200);
    dlg.set_work(railwayThread);
    dlg.exec();
    showRailwayAlignmentsParDialog = new railwayAlignmentsParDialog("railwayAlignmentPar.txt");
    showRailwayAlignmentsParDialog->show();
    connect(showRailwayAlignmentsParDialog, &railwayAlignmentsParDialog::segmentsEndPointsIndex, this, &trainStation_::recalculatePara);
}

void trainStation_::updateRailwayAlignmentsExtractProgress(int p)
{
    dlg->ui.bar_progress->setValue(p);
    dlg->exec();
}

inline bool isInliers(Vector3d p1, Vector3d p2, Vector3d p)//判断某点是否在两点之间
{
    Vector3d p1_p2 = p2 - p1;
    Vector3d p1_p = p - p1;
    double dotProduct = p1_p2[0] * p1_p[0] + p1_p2[1] * p1_p[1];
    double distanceAtoB = sqrt((p1[0] - p2[0]) * (p1[0] - p2[0]) + (p1[1] - p2[1]) * (p1[1] - p2[1]));
    double project = dotProduct / distanceAtoB;
    if (project > 0 && project < distanceAtoB)
        return true;
    else
        return false;
}

railwayAlignmentsParExtractProgress::railwayAlignmentsParExtractProgress(trainStation_* trainStation)
{
    m_trainStation = trainStation;
    connect(m_trainStation, &trainStation_::emitTrainPoints, this, &railwayAlignmentsParExtractProgress::getTrainPoints);
}

void railwayAlignmentsParExtractProgress::run()
{
    startWork();
}

void railwayAlignmentsParExtractProgress::startWork()
{
    vector<vector<Vector3d>> segment_points = m_trainStation->segmentPoints(m_left_train_sample);
    m_trainStation->optimize(segment_points);
}

void railwayAlignmentsParExtractProgress::getTrainPoints(vector<Vector3d>& left_train_sample, vector<Vector3d>& right_train_sample)
{
    m_left_train_sample = left_train_sample;
    m_right_train_sample = right_train_sample;
}

ReRailwayAlignmentsParExtractProgress::ReRailwayAlignmentsParExtractProgress(trainStation_* trainStation)
{
    m_trainStation = trainStation;
    connect(m_trainStation, &trainStation_::emitTrainPoints, this, &ReRailwayAlignmentsParExtractProgress::getTrainPoints);
    connect(m_trainStation, &trainStation_::segmentsEndPointsIndex_, this, &ReRailwayAlignmentsParExtractProgress::getSegmentsEndPoints);
    connect(m_trainStation, &trainStation_::stakeID_distance_, this, &ReRailwayAlignmentsParExtractProgress::getStakeIdDistance);
}

void ReRailwayAlignmentsParExtractProgress::run()
{
    startWork();
}

void ReRailwayAlignmentsParExtractProgress::startWork()
{
    vector<vector<Vector3d>> segment_points;
    vector<Vector3d> segment_end_points;

    int flag = 0;
    for (int i = 0; i < m_segmentsEndPoints.size(); i++)
    {
        Vector3d ends;
        for (int j = 0; j < m_segmentsEndPoints[i].size(); j++)
        {
            double mindiff = 10000000;
            for (int k = 0; k < m_stakeIdDistance.size(); k++)
            {
                double diff = abs(m_segmentsEndPoints[i][j][0] * 1000 + m_segmentsEndPoints[i][j][1] - m_stakeIdDistance[k][0] * 1000 - m_stakeIdDistance[k][1]);
                if (diff < mindiff)
                {
                    mindiff = diff;
                    flag = k;
                }
            }
            ends[j] = flag;
        }
        segment_end_points.push_back(ends);
    }

    m_trainStation->K_Dis = m_segmentsEndPoints;

    for (int i = 0; i < segment_end_points.size(); i++)
    {
        vector<Vector3d> segment_point;
        for (int j = 0; j < m_left_train_sample.size(); j++)
        {
            if (isInliers(m_left_train_sample[segment_end_points[i][0]], m_left_train_sample[segment_end_points[i][1]], m_left_train_sample[j]))
                segment_point.push_back(m_left_train_sample[j]);
        }
        segment_points.push_back(segment_point);
    }
    m_trainStation->optimize(segment_points);
}

void ReRailwayAlignmentsParExtractProgress::getTrainPoints(vector<Vector3d>& left_train_sample, vector<Vector3d>& right_train_sample)
{
    m_left_train_sample = left_train_sample;
    m_right_train_sample = right_train_sample;
}

void ReRailwayAlignmentsParExtractProgress::getSegmentsEndPoints(vector<vector<Vector3d>> segmentsEndPoints_1)
{
    m_segmentsEndPoints = segmentsEndPoints_1;
}

void ReRailwayAlignmentsParExtractProgress::getStakeIdDistance(vector<Vector3d> stakeIdDistance_1)
{
    m_stakeIdDistance = stakeIdDistance_1;
}

void trainStation_::segmentCircle(vector<Vector3d>& points, vector<int>& flags, double dis, vector<int> flag_local)//圆弧线段分割
{
    cout << "->start..." << endl;
    PointCloudT::Ptr cloud(new PointCloudT);
    cloud->resize(points.size());
    for (int i = 0; i < cloud->points.size(); i++)
    {
        cloud->points[i].x = points[i][0];
        cloud->points[i].y = points[i][1];
        cloud->points[i].z = points[i][2];
    }
    cout << "->cloud->points.size():" << cloud->points.size() << endl;
    //------------------------------- 模型估计 -------------------------------
    int count = 0;
    int max_count = 1;
    while (count < max_count)
    {
        cout << "->progress..." << endl;
        pcl::SampleConsensusModelCircle2D<PointT>::Ptr model_circle2D(new pcl::SampleConsensusModelCircle2D<PointT>(cloud));	//选择拟合点云与几何模型
        pcl::RandomSampleConsensus<PointT> ransac(model_circle2D);	//创建随机采样一致性对象
        ransac.setDistanceThreshold(dis);	//设置距离阈值，与模型距离小于0.01的点作为内点
        ransac.setMaxIterations(10000);		//设置最大迭代次数
        ransac.computeModel();				//执行模型估计

        // 输出模型参数(x-x0)^2 + (y-y0)^2 = r^2;
        Eigen::VectorXf coefficient;
        ransac.getModelCoefficients(coefficient);
        cout << "(x - " << coefficient[0] << ")^2 + "
            << "(y - " << coefficient[1] << ")^2 = "
            << coefficient[2] << "^2"
            << endl;
        if (coefficient[2] > 10000 || coefficient[2] < 500)//圆半径大于10000米则终止循环
            break;
        std::cout << "ransac.iterations_ :" << ransac.iterations_ << std::endl;

        vector<int> inliers;				//存储内点索引的向量
        ransac.getInliers(inliers);			//提取内点对应的索引

        // 根据索引提取内点
        pcl::PointCloud<PointT>::Ptr cloud_circle(new pcl::PointCloud<PointT>);
        pcl::copyPointCloud<PointT>(*cloud, inliers, *cloud_circle);

        sort(inliers.begin(), inliers.end());
        Vector3d startPt;
        Vector3d endPt;
        startPt[0] = cloud->points[inliers[0]].x;
        startPt[1] = cloud->points[inliers[0]].y;
        startPt[2] = cloud->points[inliers[0]].z;
        endPt[0] = cloud->points[inliers[inliers.size() - 1]].x;
        endPt[1] = cloud->points[inliers[inliers.size() - 1]].y;
        endPt[2] = cloud->points[inliers[inliers.size() - 1]].z;
        for (int i = 0; i < points.size(); i++)
        {
            if (isInliers(startPt, endPt, points[i]))
                flags[flag_local[i]] = 1;
        }
        string path = "circle" + to_string(count) + ".pcd";
        pcl::io::savePCDFileASCII(path, *cloud_circle);
        //========================================================================

        //inliers.clear();
        //for (int i = 0; i < cloud->points.size(); i++)
        //{
        //	Vector3d p;
        //	p[0] = cloud->points[i].x;
        //	p[1] = cloud->points[i].y;
        //	p[2] = cloud->points[i].z;
        //	if (isInliers(startPt, endPt, p))
        //		inliers.push_back(i);
        //}

  //      // 根据索引提取剩余点（外点）
  //      PointCloudT::Ptr cloud_remain(new PointCloudT);		//剩余点云
  //      pcl::IndicesPtr index_ptr(new vector<int>(inliers));//智能指针转换
  //      pcl::ExtractIndices<PointT> extract;
  //      extract.setInputCloud(cloud);
  //      extract.setIndices(index_ptr);
  //      extract.setNegative(true);
  //      extract.filter(*cloud_remain);
  //      *cloud = *cloud_remain;
        count++;
    }
}

inline bool lineIsCross(Vector3d startPt1, Vector3d endPt1, Vector3d startPt2, Vector3d endPt2)//判断两直线断是否断开
{
    Vector3d startPt1_endPt1 = endPt1 - startPt1;
    Vector3d startPt1_startPt2 = startPt2 - startPt1;
    Vector3d startPt1_endPt2 = endPt2 - startPt1;
    Vector3d endPt1_startPt2 = startPt2 - endPt1;
    Vector3d endPt1_endPt2 = endPt2 - endPt1;
    double dot1 = startPt1_endPt1.dot(startPt1_startPt2);
    double dot2 = startPt1_endPt1.dot(startPt1_endPt2);
    double dot3 = startPt1_endPt1.dot(endPt1_startPt2);
    double dot4 = startPt1_endPt1.dot(endPt1_endPt2);
    if (dot1 > 0 && dot2 > 0 && dot3 > 0 && dot4 > 0)
        return true;
    else
        return false;
}

void trainStation_::segmentLine(vector<Vector3d>& points, vector<int>& flags, double dis, vector<int> flag_local)//直线段分割
{
    //-------------------------- 加载点云 --------------------------
    PointCloudT::Ptr cloud(new PointCloudT);
    cloud->resize(points.size());
    for (int i = 0; i < points.size(); i++)
    {
        cloud->points[i].x = points[i][0];
        cloud->points[i].y = points[i][1];
        cloud->points[i].z = points[i][2];
    }
    //========================== 加载点云 ==========================

    //-------------------------- 水平投影 --------------------------
    ///如果只在XOY平面内进行拟合，而不需要空间直线拟合，可以进行投影操作
    for (size_t i = 0; i < cloud->points.size(); i++)
    {
        cloud->points[i].z = 0;
    }
    string path1 = "cloud.pcd";
    pcl::io::savePCDFileASCII(path1, *cloud);
    //========================== 水平投影 ==========================
    vector<vector<Vector3d>> linesPt;
    //------------------------- RANSAC多直线拟合 -------------------------
    int count = 0;
    int max_count = 1;	//已知的直线个数
    while (count < max_count)
    {
        pcl::SampleConsensusModelLine<PointT>::Ptr model_line(new pcl::SampleConsensusModelLine<PointT>(cloud));	//指定拟合点云与几何模型
        pcl::RandomSampleConsensus<PointT> ransac(model_line);	//创建随机采样一致性对象
        ransac.setDistanceThreshold(dis);	//内点到模型的最大距离
        ransac.setMaxIterations(10000);		//最大迭代次数
        ransac.computeModel();				//执行RANSAC空间直线拟合

       // 模型参数
        Eigen::VectorXf coefficient;
        ransac.getModelCoefficients(coefficient);
        cout << "   (x - " << coefficient[0] << ") / " << coefficient[3]
            << " = (y - " << coefficient[1] << ") / " << coefficient[4]
            << " = (z - " << coefficient[2] << ") / " << coefficient[5]
            << endl;

        std::cout << "ransac.iterations_ :" << ransac.iterations_ << std::endl;
        vector<int> inliers;				//存储内点索引的向量
        ransac.getInliers(inliers);			//提取内点对应的索引
        PointCloudT::Ptr cloud_line(new PointCloudT);	//直线内点点云
        pcl::copyPointCloud<PointT>(*cloud, inliers, *cloud_line);

        sort(inliers.begin(), inliers.end());
        Vector3d startPt;
        Vector3d endPt;
        startPt[0] = cloud->points[inliers[0]].x;
        startPt[1] = cloud->points[inliers[0]].y;
        startPt[2] = cloud->points[inliers[0]].z;
        endPt[0] = cloud->points[inliers[inliers.size() - 1]].x;
        endPt[1] = cloud->points[inliers[inliers.size() - 1]].y;
        endPt[2] = cloud->points[inliers[inliers.size() - 1]].z;

        /*bool linesIsCross = false;
        for (int i = 0; i < linesPt.size(); i++)
        {
            linesIsCross = lineIsCross(linesPt[i][0], linesPt[i][1], startPt, endPt);
            if (linesIsCross == true)
                break;
        }
        if (linesIsCross == true)
            break;*/

        for (int i = 0; i < points.size(); i++)
        {
            if (isInliers(startPt, endPt, points[i]))
                flags[flag_local[i]] = 2;
        }

        //      inliers.clear();
        //      for (int i = 0; i < cloud->points.size(); i++)
        //      {
        //          Vector3d p;
        //          p[0] = cloud->points[i].x;
        //          p[1] = cloud->points[i].y;
        //          p[2] = cloud->points[i].z;
        //          if (isInliers(startPt, endPt, p))
        //              inliers.push_back(i);
        //      }

        //      vector<Vector3d> linePt;
        //      linePt.push_back(startPt);
        //      linePt.push_back(endPt);
        //      linesPt.push_back(linePt);

              //string path = "line" + to_string(count) + ".pcd";
        //      pcl::io::savePCDFileASCII(path, *cloud_line);
              //// 根据索引提取剩余点（外点）
              //PointCloudT::Ptr cloud_remain(new PointCloudT);		//剩余点云
              //pcl::IndicesPtr index_ptr(new vector<int>(inliers));//智能指针转换
              //pcl::ExtractIndices<PointT> extract;
              //extract.setInputCloud(cloud);
              //extract.setIndices(index_ptr);
              //extract.setNegative(true);
              //extract.filter(*cloud_remain);
              //*cloud = *cloud_remain;
        count++;
    }
    //========================= RANSAC多直线拟合 =========================
}

void trainStation_::recalculatePara(vector<vector<Vector3d>> segmentsEndPointsIndex)//修改线形几何单元端点桩号后，重新计算几何单元参数
{
    vector<Vector3d> centerPoints_;
    for (int i = 0; i < sub_trainCenterPt.size(); i++)
    {
        Vector3d p;
        p = sub_trainCenterPt[i][2];
        centerPoints_.push_back(p);
    }
    emit emitTrainPoints(centerPoints_, right_train_stake);
    emit stakeID_distance_(stakeID_distance);
    emit segmentsEndPointsIndex_(segmentsEndPointsIndex);
    WidgetProgress dlg(this);
    dlg.set_timeBuff(120);
    dlg.set_work(ReRailwayThread);
    dlg.exec();
    showRailwayAlignmentsParDialog = new railwayAlignmentsParDialog("railwayAlignmentPar.txt");
    showRailwayAlignmentsParDialog->show();
    connect(showRailwayAlignmentsParDialog, &railwayAlignmentsParDialog::segmentsEndPointsIndex, this, &trainStation_::recalculatePara);
}

void trainStation_::doNextRail()//编辑下一条轨道线
{
    for (int i = 0; i < differentRailCenterPoints.size(); i++)
    {
        renderWidget_->removePointCloud("rail"  + QString::number(i));
    }

    this->disconnect(renderWidget_->toolPick.get(), 0, 0, 0);
    renderWidget_->removeAllShapes();
    sub_trainCenterPt.clear();

    trainCenterPt_image.clear();
    trainCenterPt_image = trainCenterPt;
    trainCenterPt.clear();
    trainCenterPt_sample.clear();
    vector <vector<Eigen::Vector3d>>().swap(trainCenterPt);

    seed_points.clear();
    left_dense.clear();
    right_dense.clear();
    left_train_stake.clear();
    right_train_stake.clear();
    left_train_sample.clear();
    right_train_sample.clear();

    vector<centerpoint> railCenetrpt;
    for (int i = 0; i < cloud_c.size(); i++)
    {
        centerpoint rcpt;
        rcpt.dis = stakeID_distance_2[i][0]*1000+ stakeID_distance_2[i][1];
        rcpt.points[0] = cloud_c[i].x; 
        rcpt.points[1] = cloud_c[i].y;
        rcpt.points[2] = cloud_c[i].z;
        railCenetrpt.push_back(rcpt);
    }
    differentRailCenterPoints.push_back(railCenetrpt);
    railCenetrpt.clear();

    ui->comboBox_5->clear();
	emit comboBox_5_clear();
    ui->comboBox_6->clear();
	emit comboBox_6_clear();
    ui->comboBox_5->setSizeAdjustPolicy(QComboBox::AdjustToContents);
    emit comboBox_5_setAdj();
    for (int i = 0; i < differentRailCenterPoints.size(); i++)
    {
        QString crossCloudName = tr("rail") + QString::number(i+1);
        ui->comboBox_5->addItem(crossCloudName);
		emit comboBox_5_addItem(crossCloudName);
    }

    ui->comboBox_6->setSizeAdjustPolicy(QComboBox::AdjustToContents);
	emit comboBox_6_setAdj();
    for (int i = 0; i < differentRailCenterPoints.size(); i++)
    {
        QString crossCloudName = tr("rail") + QString::number(i + 1);
        ui->comboBox_6->addItem(crossCloudName);
		emit comboBox_6_addItem(crossCloudName);
    }

    cloud_l.clear();
    cloud_c.clear();
    cloud_r.clear();

    if (breakPointID.size() > 0)
    {
        int breakPointIDnum = breakPointID.size();
        for (int i = 0; i < breakPointIDnum - 1; i++)
        {
            renderWidget_->removePointCloud("centerPoints" + QString::number(i));
        }
    }

    stakeID_distance_first_dis.clear();
    breakPointID.clear();//存储断链点的id
    K_Dis.clear();//存储各段线形的起始桩号
    dis_feature_points.clear();//定里程的特征点
    centerPointChains.clear();//断点截出的中心点链

    stakeID_distance.clear();
    stakeID_distance_2.clear();
    mid_center_points.clear();

    renderWidget_->removeShape("left_train_points");
    renderWidget_->removeShape("right_train_points");
    renderWidget_->removeShape("center_train_points");
    renderWidget_->removeShape("left_train_points123");
    renderWidget_->removePointCloud("centerPoints");

    if (label_vec_1.size() > 0)
    {
        for (int i = 0; i < label_vec_1.size(); i++)
        {
            label_vec_1[i].label->clear();
        }
        renderWidget_->removeAllShapes();
    }
    renderWidget_->removeAllShapes();

    ui->comboBox_4->clear();
    emit comboBox_4_clear();

    for (int i = 0; i < differentRailCenterPoints.size(); i++)
    {
        MyCloudPtr newPcd;
        newPcd.reset(new MyCloud);
        for (int j = 0; j < differentRailCenterPoints[i].size(); j++)
        {
            PointT P;
            P.x = differentRailCenterPoints[i][j].points[0];
            P.y = differentRailCenterPoints[i][j].points[1];
            P.z = differentRailCenterPoints[i][j].points[2];
            newPcd->cloud->points.push_back(P);
        }
        newPcd->toPointCloudGL();
        newPcd->setName("rail" + QString::number(i));
        QColor color_;
        color_ = Qt::yellow;
        Eigen::Vector4i singleColor(color_.red(), color_.green(), color_.blue(), 255);
        newPcd->setSingleColor(singleColor);
        newPcd->setAttributeMode(RENDER_COLOR_MODE::COLOR_FROM_SINGLE);
        renderWidget_->addPointCloud(newPcd, false);
    }
}

void trainStation_::clearRail()//清空轨道提取内容
{
    renderWidget_->removeShape("clicked_points_cross");
    for (int i = 0; i < differentRailCenterPoints.size(); i++)
    {
        renderWidget_->removePointCloud("rail" + QString::number(i));
    }
    differentRailCenterPoints.clear();
    switchCenterPoints.clear();
    ui->comboBox_5->clear();
	emit comboBox_5_clear();
    ui->comboBox_6->clear();
	emit comboBox_6_clear();

    this->disconnect(renderWidget_->toolPick.get(), 0, 0, 0);
    renderWidget_->removeAllShapes();
    sub_trainCenterPt.clear();
    trainCenterPt.clear();
    trainCenterPt_sample.clear();
    vector <vector<Eigen::Vector3d>>().swap(trainCenterPt);

    seed_points.clear();
    left_dense.clear();
    right_dense.clear();
    left_train_stake.clear();
    right_train_stake.clear();
    left_train_sample.clear();
    right_train_sample.clear();

    cloud_l.clear();
    cloud_c.clear();
    cloud_r.clear();

    if (breakPointID.size() > 0)
    {
        for (int i = 0; i < breakPointID.size() - 1; i++)
        {
            renderWidget_->removePointCloud("centerPoints" + QString::number(i));
        }
    }

    stakeID_distance_first_dis.clear();
    breakPointID.clear();//存储断链点的id
    K_Dis.clear();//存储各段线形的起始桩号
    dis_feature_points.clear();//定里程的特征点
    centerPointChains.clear();//断点截出的中心点链

    stakeID_distance.clear();
    stakeID_distance_2.clear();
    mid_center_points.clear();

    renderWidget_->removeShape("left_train_points");
    renderWidget_->removeShape("right_train_points");
    renderWidget_->removeShape("center_train_points");
    renderWidget_->removeShape("left_train_points123");
    renderWidget_->removePointCloud("centerPoints");

    if (label_vec_1.size() > 0)
    {
        for (int i = 0; i < label_vec_1.size(); i++)
        {
            label_vec_1[i].label->clear();
        }
        renderWidget_->removeAllShapes();
    }
    renderWidget_->removeAllShapes();

    ui->comboBox_4->clear();
    emit comboBox_4_clear();
}

void trainStation_::clearSection()//编辑下一个数据
{
    clearRail();

    if (breakPointID.size() > 0)
    {
        for (int i = 0; i < breakPointID.size() - 1; i++)
        {
            renderWidget_->removePointCloud("centerPoints" + QString::number(i));
        }
    }

    renderWidget_->removePointCloud("centerPoints");

    if (label_vec_1.size() > 0)
    {
        for (int i = 0; i < label_vec_1.size(); i++)
        {
            label_vec_1[i].label->clear();
        }
    }
    renderWidget_->removeAllShapes();

    centerPointChains.clear();
    breakPointID.clear();

    ui->comboBox_4->clear();
    emit comboBox_4_clear();

    ui->centerPtFileAddress->clear();
    ui->stakePtFileAddress->clear();

    cloud_c.clear();
    stakeID_distance_2.clear();
    stakeID_distance.clear();
    centerPoints.clear();
    centerPointNormal.clear();
    centerPointNormal_left.clear();
    centerPointNormal_right.clear();
   
    ui->comboBox_3->clear();
	emit comboBox_3_clear();

    mycloud_vec.clear();//横断面点云
    mycloud_section.clear();
    sectionNormal_.clear();//横断面中心点及法向
    sectionNormal.clear();//横断面法向
    sectionNormal_left.clear();//横断面左侧向量
    sectionNormal_right.clear();//横断面右侧向量
    key_pt_vec.clear();
    stakeID.clear();//横断面桩点(存储桩号，断面左端点与桩点距离，断面右端点与桩点距离)
    segmentStartPoints.clear();//双轨分段点
    stakeID_distance_section.clear();//桩号+里程
    section_Index.clear();

    K_Dis.clear();//存储各段线形的起始桩号

    label_vec_sec.clear();
    label_vmap_sec.clear();
    label_vec.clear();
    feature_Points.clear();
    sectionKeyCloud_vec.clear();
    Num_draw = 0;

    emit deleteSectionClouds();

   /* mycloud.cloud.reset(new PointCloudT);*/
}

void trainStation_::pkPoint()
{
    this->disconnect(renderWidget_->toolPick.get(), 0, 0, 0);
    pk_point = new trainSemanticPoints(renderWidget_);
    pk_point->show();
    pk_point->offsetX = mycloud.offset.x();
    pk_point->offsetY = mycloud.offset.y();
    pk_point->offsetZ = mycloud.offset.z();
    //pk_point->pointMode_();
    connect(pk_point, &trainSemanticPoints::pickPoint, this, [&](pcl::PointXYZRGBA& pt) {
        
        float lc, pc;
        //计算：
        /*pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        cloud->points.resize(cloud_c.size());
        for (int i = 0; i < cloud_c.size(); i++)
        {
            cloud->points[i].x = cloud_c.points[i].x;
            cloud->points[i].y = cloud_c.points[i].y;
            cloud->points[i].z = cloud_c.points[i].z;
        }*/
        pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
        std::vector<int> ptIdxByKNN(1);      //存储查询点近邻索引
        std::vector<float> ptKNN(1); 		 //存储近邻点对应距离平方
        kdtree.setInputCloud(cloud_c.makeShared());//设置搜索空间

        pcl::PointXYZ ptt;
        ptt.x = pt.x, ptt.y = pt.y, ptt.z = pt.z;
        kdtree.nearestKSearch(ptt, 1, ptIdxByKNN, ptKNN);
        Vector3d normal;
        normal[0] = ptt.x - cloud_c.points[ptIdxByKNN[0]].x;
        normal[1] = ptt.y - cloud_c.points[ptIdxByKNN[0]].y;
        lc = stakeID_distance_2[ptIdxByKNN[0]][0] * 1000 + stakeID_distance_2[ptIdxByKNN[0]][1];
        if ((normal[0] * centerPointNormal_left[ptIdxByKNN[0]][0] + normal[1] * centerPointNormal_left[ptIdxByKNN[0]][1]) > 0)
            pc = -sqrt((pt.x - cloud_c.points[ptIdxByKNN[0]].x) * (pt.x - cloud_c.points[ptIdxByKNN[0]].x) + (pt.y - cloud_c.points[ptIdxByKNN[0]].y) * (pt.y - cloud_c.points[ptIdxByKNN[0]].y));
        else
            pc = sqrt((pt.x - cloud_c.points[ptIdxByKNN[0]].x) * (pt.x - cloud_c.points[ptIdxByKNN[0]].x) + (pt.y - cloud_c.points[ptIdxByKNN[0]].y) * (pt.y - cloud_c.points[ptIdxByKNN[0]].y));
        //lc = stakeID_distance_2[ptIdxByKNN[0]][0] * 1000 + stakeID_distance_2[ptIdxByKNN[0]][1];
        //pc = sqrt((pt.x - cloud_c.points[ptIdxByKNN[0]].x) * (pt.x - cloud_c.points[ptIdxByKNN[0]].x) + (pt.y - cloud_c.points[ptIdxByKNN[0]].y) * (pt.y - cloud_c.points[ptIdxByKNN[0]].y));
        pk_point->setLiCheng(lc);
        pk_point->setPianCha(pc);
        });
}

void trainStation_::show_index()
{
    if (stakeID_distance_2.size() == 0)
    {
        QMessageBox::information(NULL, "", "请设置里程！");
        return;
    }

    double dis = 0;
    double sum_dis = 0;
    label_points label_;

    int draw_flag = 0;
    for (int i = 0; i < cloud_c.size() - 100;i++)
    {
            pcl::PointXYZ cen, end;
            cen = cloud_c[i];

            Vector3d nor, cen2end;
            nor[0] = cloud_c.points[i + 100].x - cen.x;
            nor[1] = cloud_c.points[i + 100].y - cen.y;
            nor[2] = 0;
            cen2end[0] = -nor[1];
            cen2end[1] = nor[0];
            cen2end[2] = 0;

            pcl::PointCloud<pcl::PointXYZ>::Ptr cen_end(new pcl::PointCloud<pcl::PointXYZ>);
            draw_flag = 0;
            if ((abs(fmod(stakeID_distance_2[i][0] * 1000 + stakeID_distance_2[i][1], 10)) < 0.000001) || (abs(fmod(stakeID_distance_2[i][0] * 1000 + stakeID_distance_2[i][1], 10) - 10) < 0.000001))
            {
                end.x = cen.x + 1 * cen2end[0] / sqrt(cen2end[0] * cen2end[0] + cen2end[1] * cen2end[1]);
                end.y = cen.y + 1 * cen2end[1] / sqrt(cen2end[0] * cen2end[0] + cen2end[1] * cen2end[1]);
                end.z = cen.z;
                draw_flag = 1;
            }
            if ((abs(fmod(stakeID_distance_2[i][0] * 1000 + stakeID_distance_2[i][1], 100)) < 0.000001) || (abs(fmod(stakeID_distance_2[i][0] * 1000 + stakeID_distance_2[i][1], 100) - 100) < 0.000001))
            {
                end.x = cen.x + 2 * cen2end[0] / sqrt(cen2end[0] * cen2end[0] + cen2end[1] * cen2end[1]);
                end.y = cen.y + 2 * cen2end[1] / sqrt(cen2end[0] * cen2end[0] + cen2end[1] * cen2end[1]);
                end.z = cen.z;
                draw_flag = 1;
            }
            if ((abs(fmod(stakeID_distance_2[i][0] * 1000 + stakeID_distance_2[i][1], 1000)) < 0.000001) || (abs(fmod(stakeID_distance_2[i][0] * 1000 + stakeID_distance_2[i][1], 1000) - 1000) < 0.000001))
            {
                end.x = cen.x + 4 * cen2end[0] / sqrt(cen2end[0] * cen2end[0] + cen2end[1] * cen2end[1]);
                end.y = cen.y + 4 * cen2end[1] / sqrt(cen2end[0] * cen2end[0] + cen2end[1] * cen2end[1]);
                end.z = cen.z;
                draw_flag = 1;
            }

            if (draw_flag == 0)
                continue;

            cen_end->push_back(cen);
            cen_end->push_back(end);
            renderWidget_->addLines(cen_end, QString::number(i), 255, 0, 0, 1);

            /********************************图像绘制里程刻度******************************/
            std::vector<double> sxy_exy_dis;
            sxy_exy_dis.push_back(cen.x + mycloud.offset.x());
            sxy_exy_dis.push_back(cen.y + mycloud.offset.y());
            sxy_exy_dis.push_back(end.x + mycloud.offset.x());
            sxy_exy_dis.push_back(end.y + mycloud.offset.y());
            sxy_exy_dis.push_back(stakeID_distance_2[i][0] * 1000 + stakeID_distance_2[i][1]);
            label_img.push_back(sxy_exy_dis);
            sxy_exy_dis.clear();
            /******************************************************************************/

            Vector3f end1;
            end1[0] = end.x;
            end1[1] = end.y;
            end1[2] = end.z;
            Eigen::Vector2f label_Pos = this->renderWidget_->camera->convert_3dTo2d(end1);
            QLabel* label = new QLabel(this->renderWidget_);
            label->setAttribute(Qt::WA_TranslucentBackground, true);
            label->setText(QString::number(stakeID_distance_2[i][0] * 1000 + stakeID_distance_2[i][1], 'f', 2));
            label->setGeometry(label_Pos.x(), label_Pos.y(), 150, 30);
            QFont font("Arial", 10);
            label->setFont(font);
            label_.label = label;
            label_.point_3D.x() = end.x;
            label_.point_3D.y() = end.y;
            label_.point_3D.z() = end.z;
            label_vec_1.push_back(label_);
            dis = 0;
    }

    for (int i = 0; i < label_vec_1.size(); i++)
    {
        label_vec_1[i].label->show();
    }

    renderWidget_->removePointCloud("centerPoints");
    ui->comboBox_4->clear();
	emit comboBox_4_clear();
   
    std::sort(breakPointID.begin(), breakPointID.end());
    for (int i = 0; i < breakPointID.size() - 1; i++)
    {
        vector<centerpoint> cpts;
        for (int j = breakPointID[i]; j <= breakPointID[i + 1]; j++)
        {
            centerpoint cp;
            cp.points[0] = cloud_c.points[j].x;
            cp.points[1] = cloud_c.points[j].y;
            cp.points[2] = cloud_c.points[j].z;
            if (trainCenterPt.size() > 0)
            {
                cp.l_points[0] = trainCenterPt[j][0][0];
                cp.l_points[1] = trainCenterPt[j][0][1];
                cp.l_points[2] = trainCenterPt[j][0][2];
                cp.r_points[0] = trainCenterPt[j][1][0];
                cp.r_points[1] = trainCenterPt[j][1][1];
                cp.r_points[2] = trainCenterPt[j][1][2];
            }
            cp.dis = stakeID_distance_2[j][0] * 1000 + stakeID_distance_2[j][1];
            cpts.push_back(cp);
        }

        MyCloudPtr newPcd;
        newPcd.reset(new MyCloud);

        for (int k = 0; k < cpts.size(); k++)
        {
            PointT P;
            P.x = cpts[k].points[0];
            P.y = cpts[k].points[1];
            P.z = cpts[k].points[2];
            newPcd->cloud->points.push_back(P);
        }
        newPcd->toPointCloudGL();
        newPcd->setName("centerPoints" + QString::number(i));
        QColor color_;
        if ((i % 3) == 0)
        {
            color_ = Qt::yellow;
        }
        if ((i % 3) == 1)
        {
            color_ = Qt::red;
        }
        if ((i % 3) == 2)
        {
            color_ = Qt::blue;
        }
        Eigen::Vector4i singleColor(color_.red(), color_.green(), color_.blue(), 255);
        newPcd->setSingleColor(singleColor);
        newPcd->setAttributeMode(RENDER_COLOR_MODE::COLOR_FROM_SINGLE);
        renderWidget_->addPointCloud(newPcd, false);

        centerPointChains.push_back(cpts);
        cpts.clear();
    }



    ui->comboBox_4->setSizeAdjustPolicy(QComboBox::AdjustToContents);
    emit comboBox_4_setAdj();
    for (int i = 0; i < breakPointID.size() - 1; i++)
    {
        QString crossCloudName = tr("K") + QString::number(stakeID_distance_2[breakPointID[i]][0]) + tr("+") + QString::number(stakeID_distance_2[breakPointID[i]][1]) + tr("--") + tr("K") + QString::number(stakeID_distance_2[breakPointID[i + 1] - 1][0]) + tr("+") + QString::number((stakeID_distance_2[breakPointID[i + 1] - 1][1]));
        ui->comboBox_4->addItem(crossCloudName);
        emit comboBox_4_addItem(crossCloudName);
    }

	this->disconnect(renderWidget_->toolPick.get(), 0, 0, 0);
	renderWidget_->toolManager->changeTool(PickPointTool);
	viewerEvent_callback = connect(renderWidget_->toolPick.get(), &ToolPick::pickPointCallback, this, &trainStation_::get_index, Qt::UniqueConnection);
}

void trainStation_::get_index(Eigen::Vector3f& worldPoint)
{
    QString cirle_id = "temp_cirle";
    renderWidget_->removeShape("temp_pc_index");

	//Eigen::Vector3f worldPoint = renderWidget_->camera->convert_2dTo3dPlane2(Point);
	pcl::PointXYZ using_point;
	using_point.x = worldPoint[0];
	using_point.y = worldPoint[1];
	using_point.z = worldPoint[2];
	pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);

	cloud->points.resize(cloud_c.size());

	for (int i = 0; i < cloud_c.size(); i++)
	{
		cloud->points[i].x = cloud_c.points[i].x;
		cloud->points[i].y = cloud_c.points[i].y;
		cloud->points[i].z = cloud_c.points[i].z;
	}

	pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
	std::vector<int> ptIdxByKNN(1);      //存储查询点近邻索引
	std::vector<float> ptKNN(1); 		 //存储近邻点对应距离平方
	kdtree.setInputCloud(cloud);//设置搜索空间
	int n = kdtree.nearestKSearch(using_point, 1, ptIdxByKNN, ptKNN);
     
	double index = stakeID_distance_2[ptIdxByKNN[0]][0] * 1000 + stakeID_distance_2[ptIdxByKNN[0]][1];

    float R = 0.2;

    drawCircle_temp(cloud->points[ptIdxByKNN[0]], R, cirle_id);

    pcl::PointCloud<pcl::PointXYZ>::Ptr pc(new pcl::PointCloud<pcl::PointXYZ>);
    pc->push_back(cloud->points[ptIdxByKNN[0]]);
    renderWidget_->addPoints(pc, "temp_pc");

	QMessageBox::information(NULL, "", "里程:  "+QString::number(index,'f',2));



}
void trainStation_::method_callback(int method)
{
    if (method == 1)
        ui->radioButton->setChecked(true);
	if (method == 2)
		ui->radioButton_2->setChecked(true);
	if (method == 3)
		ui->radioButton_3->setChecked(true);
	if (method == 4)
		ui->radioButton_4->setChecked(true);
}
void trainStation_::left_right_callback(int LR)
{
	if (LR == 1)
		ui->checkBox_5->setChecked(true);
	if (LR == 2)
		ui->checkBox_6->setChecked(true);

}

void trainStation_::lineEdit_textChanged_CCB(QString Text)
{
    ui->lineEdit->setText(Text);
}
void trainStation_::lineEdit_2_textChanged_CCB(QString Text)
{
    ui->lineEdit_2->setText(Text);
}
void trainStation_::sectionWidth_textChanged_CCB(QString Text)
{
    ui->sectionWidth->setText(Text);
}
void trainStation_::sectionLong_2_textChanged_CCB(QString Text)
{
    ui->sectionLong_2->setText(Text);
}
void trainStation_::sectionLong_textChanged_CCB(QString Text)
{
	ui->sectionLong->setText(Text);
}
void trainStation_::sectionStep_textChanged_CCB(QString Text)
{
    ui->sectionStep->setText(Text);
}
void trainStation_::sectionStep_2_textChanged_CCB(QString Text)
{
    ui->sectionStep_2->setText(Text);
}
void trainStation_::distance_textChanged_CCB(QString Text)
{
	ui->distance->setText(Text);
}
void trainStation_::comboBox_3_idexChanged_CCB(int curindex)
{
    ui->comboBox_3->setCurrentIndex(curindex);
}
void trainStation_::comboBox_4_idexChanged_CCB(int curindex)
{
    ui->comboBox_4->setCurrentIndex(curindex);
}
void trainStation_::comboBox_5_idexChanged_CCB(int curindex)
{
	ui->comboBox_5->setCurrentIndex(curindex);
}
void trainStation_::comboBox_6_idexChanged_CCB(int curindex)
{
	ui->comboBox_6->setCurrentIndex(curindex);
}

void trainStation_::generate_distance_id()
{
    
    if (trainCenterPt_sample.size() > 0)
    {
        int flag = 1;
        if (ui->checkBox_5->isChecked())
        {
            flag = 1;
            QMessageBox::information(NULL, "", "1");
        }
        if (ui->checkBox_6->isChecked())
        {
            flag = -1;
            QMessageBox::information(NULL, "", "-1");
        }
        if (!ui->checkBox_5->isChecked()&& !ui->checkBox_6->isChecked())
        {
            flag = 0;
            QMessageBox::information(NULL, "", "0");
        }
      

        for (int i = 0; i < trainCenterPt.size(); i++)
        {
            double dx = (trainCenterPt[i][0][0] - trainCenterPt[i][1][0])/sqrt((trainCenterPt[i][0][0] - trainCenterPt[i][1][0])* (trainCenterPt[i][0][0] - trainCenterPt[i][1][0])+
                (trainCenterPt[i][0][1] - trainCenterPt[i][1][1]) * (trainCenterPt[i][0][1] - trainCenterPt[i][1][1]));
            double dy = (trainCenterPt[i][0][1] - trainCenterPt[i][1][1]) / sqrt((trainCenterPt[i][0][0] - trainCenterPt[i][1][0]) * (trainCenterPt[i][0][0] - trainCenterPt[i][1][0]) +
                (trainCenterPt[i][0][1] - trainCenterPt[i][1][1]) * (trainCenterPt[i][0][1] - trainCenterPt[i][1][1]));
            for (int j = 0; j < 3; j++)
            {
                trainCenterPt[i][j][0] +=  flag * 0.005 * dx;
                trainCenterPt[i][j][1] +=  flag * 0.005 * dy;
                trainCenterPt[i][j][2] +=0 /*(- 0.05)*/;
            }
        }
    }

    trainCenterPt_sample.clear();

    if (!ui->radioButton->isChecked()&& !ui->radioButton_2->isChecked() && !ui->radioButton_3->isChecked()&& !ui->radioButton_4->isChecked())
    {
        QMessageBox::information(NULL, "", "请选择里程设置方式！");
        return;
    }

    if (trainCenterPt.size()==0)
    {
        QMessageBox::information(NULL, "", "请先提取轨道点！");
        return;
    }

    if (centerPointChains.size()>1)
    {
        QMessageBox::information(NULL, "", "请清除断链！");
        return;
    }

    if(label_vec_1.size()>0)
    {
        for (int i = 0; i < label_vec_1.size(); i++)
        {
            label_vec_1[i].label->clear();
        }
        renderWidget_->removeAllShapes();
    }
   
    label_vec_1.clear();
    dis_feature_points.clear();
    breakPointID.clear();
    stakeID_distance_first_dis.clear();
    stakeID_distance_2.clear();
    ui->comboBox_4->clear();
    emit comboBox_4_clear();

    centerPointChains.clear();
    cloud_c.clear();
  


    for (int i = 0; i < trainCenterPt.size(); i++)
    {
        pcl::PointXYZ c_p;
        c_p.x = trainCenterPt[i][2][0];
        c_p.y = trainCenterPt[i][2][1];
        c_p.z = trainCenterPt[i][2][2];
        cloud_c.push_back(c_p);
    }

	breakPointID.push_back(0);
	breakPointID.push_back(cloud_c.size() - 1);
    MyCloudPtr newPcd;
    newPcd.reset(new MyCloud);

    for (int i = 0; i < cloud_c.size(); i++)
    {
        PointT P;
        P.x = cloud_c.points[i].x;
        P.y = cloud_c.points[i].y;
        P.z = cloud_c.points[i].z;
        newPcd->cloud->points.push_back(P);
    }
    newPcd->toPointCloudGL();
    newPcd->setName("centerPoints");
    renderWidget_->removeShape("left_train_points");
    renderWidget_->removeShape("right_train_points");
    renderWidget_->removeShape("center_train_points");
    QColor color_ = Qt::yellow;
	Eigen::Vector4i singleColor(color_.red(), color_.green(), color_.blue(), 255);
    newPcd->setSingleColor(singleColor);
    newPcd->setAttributeMode(RENDER_COLOR_MODE::COLOR_FROM_SINGLE);
    renderWidget_->addPointCloud(newPcd,false);

	this->disconnect(viewerEvent_callback);
	renderWidget_->toolManager->changeTool(PickPointTool);
	viewerEvent_callback = connect(renderWidget_->toolPick.get(), &ToolPick::pickPointCallback, this, &trainStation_::callBack_seedFeaturePoints, Qt::UniqueConnection);
}

void trainStation_::update_distance()
{
    if (stakeID_distance_2.size() == 0)
    {
        QMessageBox::information(NULL, "", "请首先设置里程！");
        return;
    }

    if (label_vec_1.size() > 0)
    {
        for (int i = 0; i < label_vec_1.size(); i++)
        {
            label_vec_1[i].label->clear();
        }
        renderWidget_->removeAllShapes();
    }
    label_vec_1.clear();
    for (int i = 0; i < breakPointID.size() - 1; i++)
    {
        renderWidget_->removePointCloud("centerPoints" + QString::number(i));
    }
    renderWidget_->removePointCloud("centerPoints");
    MyCloudPtr newPcd;
    newPcd.reset(new MyCloud);

    for (int i = 0; i < cloud_c.size(); i++)
    {
        PointT P;
        P.x = cloud_c.points[i].x;
        P.y = cloud_c.points[i].y;
        P.z = cloud_c.points[i].z;
        newPcd->cloud->points.push_back(P);
    }
    newPcd->toPointCloudGL();
    newPcd->setName("centerPoints");
    QColor color_ = Qt::yellow;
    Eigen::Vector4i singleColor(color_.red(), color_.green(), color_.blue(), 255);
    newPcd->setSingleColor(singleColor);
    newPcd->setAttributeMode(RENDER_COLOR_MODE::COLOR_FROM_SINGLE);
    renderWidget_->addPointCloud(newPcd, false);

    for (int i = 0; i < breakPointID.size() - 1; i++)
    {
        renderWidget_->removePointCloud("centerPoints" + QString::number(i));
    }
    stakeID_distance_2 = stakeID_distance_first_dis;
    breakPointID.clear();
    centerPointChains.clear();
    ui->comboBox_4->clear();
    emit comboBox_4_clear();
    breakPointID.push_back(0);
    breakPointID.push_back(cloud_c.size() - 1);
	this->disconnect(renderWidget_->toolPick.get(), 0, 0, 0);
	renderWidget_->toolManager->changeTool(PickPointTool);
	viewerEvent_callback = connect(renderWidget_->toolPick.get(), &ToolPick::pickPointCallback, this, &trainStation_::get_update_center_point, Qt::UniqueConnection);
}

void trainStation_::get_update_center_point(Eigen::Vector3f& worldPoint)
{
	pcl::PointXYZ using_point1;
	using_point1.x = worldPoint[0];
	using_point1.y = worldPoint[1];
	using_point1.z = worldPoint[2];

	Vector3d p;
	p[0] = using_point1.x;
	p[1] = using_point1.y;
	p[2] = using_point1.z;
	dis_feature_points.push_back(p);

    pcl::PointCloud<pcl::PointXYZ>::Ptr selectPoint(new pcl::PointCloud<pcl::PointXYZ>);
    selectPoint->points.push_back(using_point1);
    renderWidget_->removeShape("clicked_points");
    renderWidget_->addPoints(selectPoint, "clicked_points", 255, 85, 255, 10);

	pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);

	cloud->points.resize(cloud_c.size());

	for (int i = 0; i < cloud_c.size(); i++)
	{
		cloud->points[i].x = cloud_c.points[i].x;
		cloud->points[i].y = cloud_c.points[i].y;
		cloud->points[i].z = cloud_c.points[i].z;
	}

	if (ui->radioButton->isChecked() && dis_feature_points.size() == 1)
	{
		//Eigen::Vector3f worldPoint = renderWidget_->camera->convert_2dTo3dPlane2(Point);
		pcl::PointXYZ using_point;
		using_point.x = dis_feature_points[0][0];
		using_point.y = dis_feature_points[0][1];
		using_point.z = dis_feature_points[0][2];

		pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
		std::vector<int> ptIdxByKNN(1);      //存储查询点近邻索引
		std::vector<float> ptKNN(1); 		 //存储近邻点对应距离平方
		kdtree.setInputCloud(cloud);//设置搜索空间
		int n = kdtree.nearestKSearch(using_point, 1, ptIdxByKNN, ptKNN);

       

		pcl::PointCloud<pcl::PointXYZ>::Ptr line_points(new pcl::PointCloud<pcl::PointXYZ>);
		line_points->push_back(using_point);
		line_points->push_back(cloud->points[ptIdxByKNN[0]]);
        
		renderWidget_->addLines(line_points, "1", 255, 0, 0, 10);

		referenceCenterPt[0] = cloud_c.points[ptIdxByKNN[0]].x;
		referenceCenterPt[1] = cloud_c.points[ptIdxByKNN[0]].y;
		referenceCenterPt[2] = 0;

        double distance = stakeID_distance_2[ptIdxByKNN[0]][0] * 1000 + stakeID_distance_2[ptIdxByKNN[0]][1];
        bool ok;
        QString text = QInputDialog::getText(this, tr("里程修改"), tr("请输入修改里程："), QLineEdit::Normal, QString::number(distance,'f',2), &ok);
        if (ok)
        {
            breakPointID.push_back(ptIdxByKNN[0]);

            referenceCenterID = int(text.toDouble()) / 1000;
            centerPtStartDistance = fmod(text.toDouble(), 1000);

            double diff = text.toDouble() - distance;
            for (int i = ptIdxByKNN[0]; i < stakeID_distance_2.size(); i++)
            {
                distance = stakeID_distance_2[i][0] * 1000 + stakeID_distance_2[i][1] + diff;
                stakeID_distance_2[i][0] = int(distance) / 1000;
                stakeID_distance_2[i][1] = fmod(distance, 1000);
                if (abs(fmod(distance, 1000) - 1000) < 0.000001)
                {
                    stakeID_distance_2[i][0]++;
                    stakeID_distance_2[i][1] = 0;
                }
            }
            QMessageBox::information(NULL, "", "里程修改完成！");
            renderWidget_->removeShape("1");
            renderWidget_->removeShape("clicked_points");
            dis_feature_points.clear();

            ptIdxByKNN.clear();
            ptKNN.clear();
        }
        else
        {
            renderWidget_->removeShape("1");
            renderWidget_->removeShape("clicked_points");
            dis_feature_points.clear();

            ptIdxByKNN.clear();
            ptKNN.clear();
            return;
        }
	}
	if (ui->radioButton_2->isChecked() && dis_feature_points.size() == 2)
	{
		pcl::PointXYZ p1, p2;
		p1.x = dis_feature_points[0][0];
		p1.y = dis_feature_points[0][1];
		p1.z = dis_feature_points[0][2];
		p2.x = dis_feature_points[1][0];
		p2.y = dis_feature_points[1][1];
		p2.z = dis_feature_points[1][2];

        
		pcl::PointCloud<pcl::PointXYZ>::Ptr line_points_hori(new pcl::PointCloud<pcl::PointXYZ>);
		line_points_hori->push_back(p1);
		line_points_hori->push_back(p2);
		renderWidget_->addLines(line_points_hori, "1", 255, 0, 0, 10);
		//Eigen::Vector3f worldPoint = renderWidget_->camera->convert_2dTo3dPlane2(Point);
		pcl::PointXYZ using_point;
		using_point.x = (p1.x + p2.x) / 2;
		using_point.y = (p1.y + p2.y) / 2;
		using_point.z = (p1.z + p2.z) / 2;

		pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
		std::vector<int> ptIdxByKNN(1);      //存储查询点近邻索引
		std::vector<float> ptKNN(1); 		 //存储近邻点对应距离平方
		kdtree.setInputCloud(cloud);//设置搜索空间
		int n = kdtree.nearestKSearch(using_point, 1, ptIdxByKNN, ptKNN);

       

		pcl::PointCloud<pcl::PointXYZ>::Ptr line_points_v(new pcl::PointCloud<pcl::PointXYZ>);
		line_points_v->push_back(using_point);
		line_points_v->push_back(cloud->points[ptIdxByKNN[0]]);

		renderWidget_->addLines(line_points_v, "2", 255, 0, 0, 10);
		referenceCenterPt[0] = cloud_c.points[ptIdxByKNN[0]].x;
		referenceCenterPt[1] = cloud_c.points[ptIdxByKNN[0]].y;
		referenceCenterPt[2] = 0;
        

        double distance = stakeID_distance_2[ptIdxByKNN[0]][0] * 1000 + stakeID_distance_2[ptIdxByKNN[0]][1];
        bool ok;
        QString text = QInputDialog::getText(this, tr("修改里程输入"), tr("请输入修改里程："), QLineEdit::Normal, QString::number(distance, 'f', 2), &ok);
        if (ok)
        {
            breakPointID.push_back(ptIdxByKNN[0]);
            referenceCenterID = int(text.toDouble()) / 1000;
            centerPtStartDistance = fmod(text.toDouble(), 1000);

            double diff = text.toDouble() - distance;
            for (int i = ptIdxByKNN[0]; i < stakeID_distance_2.size(); i++)
            {
                distance = stakeID_distance_2[i][0] * 1000 + stakeID_distance_2[i][1] + diff;
                stakeID_distance_2[i][0] = int(distance) / 1000;
                stakeID_distance_2[i][1] = fmod(distance, 1000);
                if (abs(fmod(distance, 1000) - 1000) < 0.000001)
                {
                    stakeID_distance_2[i][0]++;
                    stakeID_distance_2[i][1] = 0;
                }
            }
            QMessageBox::information(NULL, "", "里程修改完成！");
            renderWidget_->removeShape("1");
            renderWidget_->removeShape("2");
            renderWidget_->removeShape("clicked_points");
            dis_feature_points.clear();

            ptIdxByKNN.clear();
            ptKNN.clear();
        }
        else
        {
            renderWidget_->removeShape("1");
            renderWidget_->removeShape("2");
            renderWidget_->removeShape("clicked_points");
            dis_feature_points.clear();

            ptIdxByKNN.clear();
            ptKNN.clear();
            return;
        }
	}
    if (ui->radioButton_3->isChecked() && dis_feature_points.size() == 4)
    {
        pcl::PointXYZ p1, p2, p3, p4, p_left_mid, p_right_mid, cross;
        p1.x = dis_feature_points[0][0];
        p1.y = dis_feature_points[0][1];
        p1.z = dis_feature_points[0][2];
        p2.x = dis_feature_points[1][0];
        p2.y = dis_feature_points[1][1];
        p2.z = dis_feature_points[1][2];
        p3.x = dis_feature_points[2][0];
        p3.y = dis_feature_points[2][1];
        p3.z = dis_feature_points[2][2];
        p4.x = dis_feature_points[3][0];
        p4.y = dis_feature_points[3][1];
        p4.z = dis_feature_points[3][2];
        p_left_mid.x = (p1.x + p2.x) / 2;
        p_left_mid.y = (p1.y + p2.y) / 2;
        p_left_mid.z = (p1.z + p2.z) / 2;
        p_right_mid.x = (p3.x + p4.x) / 2;
        p_right_mid.y = (p3.y + p4.y) / 2;
        p_right_mid.z = (p3.z + p4.z) / 2;

        
        pcl::PointCloud<pcl::PointXYZ>::Ptr line_points_left(new pcl::PointCloud<pcl::PointXYZ>);
        line_points_left->push_back(p1);
        line_points_left->push_back(p2);
        renderWidget_->addLines(line_points_left, "1", 255, 0, 0, 10);
        pcl::PointCloud<pcl::PointXYZ>::Ptr line_points_right(new pcl::PointCloud<pcl::PointXYZ>);
        line_points_right->push_back(p3);
        line_points_right->push_back(p4);
        renderWidget_->addLines(line_points_right, "2", 255, 0, 0, 10);
        pcl::PointCloud<pcl::PointXYZ>::Ptr line_points_mid(new pcl::PointCloud<pcl::PointXYZ>);
        line_points_mid->push_back(p_left_mid);
        line_points_mid->push_back(p_right_mid);
        renderWidget_->addLines(line_points_mid, "3", 255, 0, 0, 10);

        Vector3d lp1, lp2, cloud_p;
        lp1[0] = p_left_mid.x;
        lp1[1] = p_left_mid.y;
        lp1[2] = p_left_mid.z;
        lp2[0] = p_right_mid.x;
        lp2[1] = p_right_mid.y;
        lp2[2] = p_right_mid.z;
        double mindis = 100000000, pToLineDis = 0;
        int flag_min_dis = 0;

        for (int i = 0; i < cloud_c.size(); i++)
        {
            cloud_p[0] = cloud_c.points[i].x;
            cloud_p[1] = cloud_c.points[i].y;
            cloud_p[2] = cloud_c.points[i].z;
            pToLineDis = abs(dis(lp1, lp2, cloud_p));
            if (pToLineDis < mindis)
            {
                mindis = pToLineDis;
                flag_min_dis = i;
            }
        }

       
        cross.x = cloud_c.points[flag_min_dis].x;
        cross.y = cloud_c.points[flag_min_dis].y;
        cross.z = cloud_c.points[flag_min_dis].z;
        pcl::PointCloud<pcl::PointXYZ>::Ptr cross_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        cross_cloud->push_back(cross);
        renderWidget_->addPoints(cross_cloud, "4", 255, 0, 0, 10);

        referenceCenterPt[0] = cloud_c.points[flag_min_dis].x;
        referenceCenterPt[1] = cloud_c.points[flag_min_dis].y;
        referenceCenterPt[2] = 0;

        double distance = stakeID_distance_2[flag_min_dis][0] * 1000 + stakeID_distance_2[flag_min_dis][1];
        bool ok;
        QString text = QInputDialog::getText(this, tr("修改里程输入"), tr("请输入修改里程："), QLineEdit::Normal, QString::number(distance, 'f', 2), &ok);
        if(ok)
        {
            breakPointID.push_back(flag_min_dis);
            referenceCenterID = int(text.toDouble()) / 1000;
            centerPtStartDistance = fmod(text.toDouble(), 1000);

            double diff = text.toDouble() - distance;
            for (int i = flag_min_dis; i < stakeID_distance_2.size(); i++)
            {
                distance = stakeID_distance_2[i][0] * 1000 + stakeID_distance_2[i][1] + diff;
                stakeID_distance_2[i][0] = int(distance) / 1000;
                stakeID_distance_2[i][1] = fmod(distance, 1000);
                if (abs(fmod(distance, 1000) - 1000) < 0.000001)
                {
                    stakeID_distance_2[i][0]++;
                    stakeID_distance_2[i][1] = 0;
                }
            }
            QMessageBox::information(NULL, "", "里程修改完成！");
            renderWidget_->removeShape("1");
            renderWidget_->removeShape("2");
            renderWidget_->removeShape("3");
            renderWidget_->removeShape("4");
            renderWidget_->removeShape("clicked_points");
            dis_feature_points.clear();
        }
        else
        {
            renderWidget_->removeShape("1");
            renderWidget_->removeShape("2");
            renderWidget_->removeShape("3");
            renderWidget_->removeShape("4");
            renderWidget_->removeShape("clicked_points");
            dis_feature_points.clear();
            return;
        }
    }
    if (ui->radioButton_4->isChecked() && dis_feature_points.size() == 2)
    {
        pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
        std::vector<int> ptIdxByKNN(1);      //存储查询点近邻索引
        std::vector<float> ptKNN(1); 		 //存储近邻点对应距离平方
        kdtree.setInputCloud(cloud);//设置搜索空间
       
        int flag_start = 0, flag_end = 0, flag_mid = 0;
        pcl::PointXYZ using_point;
        using_point.x = dis_feature_points[0][0];
        using_point.y = dis_feature_points[0][1];
        using_point.z = dis_feature_points[0][2];
        kdtree.nearestKSearch(using_point, 1, ptIdxByKNN, ptKNN);
        flag_start = ptIdxByKNN[0];

        pcl::PointCloud<pcl::PointXYZ>::Ptr line_points1(new pcl::PointCloud<pcl::PointXYZ>);
        line_points1->push_back(using_point);
        line_points1->push_back(cloud->points[flag_start]);
        renderWidget_->addLines(line_points1, "1", 255, 0, 0, 10);

        ptIdxByKNN.clear();
        ptKNN.clear();

        using_point.x = dis_feature_points[1][0];
        using_point.y = dis_feature_points[1][1];
        using_point.z = dis_feature_points[1][2];
        kdtree.nearestKSearch(using_point, 1, ptIdxByKNN, ptKNN);
        flag_end = ptIdxByKNN[0];

        flag_mid = int((flag_start + flag_end) / 2);

      

        pcl::PointCloud<pcl::PointXYZ>::Ptr line_points2(new pcl::PointCloud<pcl::PointXYZ>);
        line_points2->push_back(using_point);
        line_points2->push_back(cloud->points[flag_end]);
        renderWidget_->addLines(line_points2, "2", 255, 0, 0, 10);

        pcl::PointXYZ midPt;
        midPt.x = cloud_c.points[flag_mid].x;
        midPt.y = cloud_c.points[flag_mid].y;
        midPt.z = cloud_c.points[flag_mid].z;
        pcl::PointCloud<pcl::PointXYZ>::Ptr mid_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        mid_cloud->push_back(midPt);
        renderWidget_->addPoints(mid_cloud, "3", 255, 0, 0, 10);

        referenceCenterPt[0] = cloud_c.points[flag_mid].x;
        referenceCenterPt[1] = cloud_c.points[flag_mid].y;
        referenceCenterPt[2] = 0;

        double distance = stakeID_distance_2[flag_mid][0] * 1000 + stakeID_distance_2[flag_mid][1];
        bool ok;
        QString text = QInputDialog::getText(this, tr("修改里程输入"), tr("请输入修改里程："), QLineEdit::Normal, QString::number(distance, 'f', 2), &ok);
        if(ok)
        {
            breakPointID.push_back(flag_mid);
            referenceCenterID = int(text.toDouble()) / 1000;
            centerPtStartDistance = fmod(text.toDouble(), 1000);

            double diff = text.toDouble() - distance;
            for (int i = flag_mid; i < stakeID_distance_2.size(); i++)
            {
                distance = stakeID_distance_2[i][0] * 1000 + stakeID_distance_2[i][1] + diff;
                stakeID_distance_2[i][0] = int(distance) / 1000;
                stakeID_distance_2[i][1] = fmod(distance, 1000);
                if (abs(fmod(distance, 1000) - 1000) < 0.000001)
                {
                    stakeID_distance_2[i][0]++;
                    stakeID_distance_2[i][1] = 0;
                }
            }
            QMessageBox::information(NULL, "", "里程修改完成！");
            renderWidget_->removeShape("1");
            renderWidget_->removeShape("2");
            renderWidget_->removeShape("3");
            renderWidget_->removeShape("clicked_points");
            dis_feature_points.clear();

            ptIdxByKNN.clear();
            ptKNN.clear();
        }
        else
        {
            renderWidget_->removeShape("1");
            renderWidget_->removeShape("2");
            renderWidget_->removeShape("3");
            renderWidget_->removeShape("clicked_points");
            dis_feature_points.clear();

            ptIdxByKNN.clear();
            ptKNN.clear();
            return;
        }
    }
}

void trainStation_::add_section()//手动添加横断面
{
	this->disconnect(renderWidget_->toolPick.get(), 0, 0, 0);
	renderWidget_->toolManager->changeTool(PickPointTool);
	viewerEvent_callback = connect(renderWidget_->toolPick.get(), &ToolPick::pickPointCallback, this, &trainStation_::do_AddSection, Qt::UniqueConnection);
}

void trainStation_::do_AddSection(Eigen::Vector3f& worldPoint)
{
    if (centerPoints.size() < 1 || stakeID_distance_section.size() < 2)
    {
        return;
    }

	//Eigen::Vector3f worldPoint = renderWidget_->camera->convert_2dTo3dPlane2(Point);
	pcl::PointXYZ using_point;
	using_point.x = worldPoint[0];
	using_point.y = worldPoint[1];
	using_point.z = worldPoint[2];
	std::vector<label_points> label_vec_v;
	pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);

	cloud->points.resize(centerPoints.size());
#pragma omp parallel for
	for (int i = 0; i < centerPoints.size(); i++)
	{
		cloud->points[i].x = centerPoints[i][0];
		cloud->points[i].y = centerPoints[i][1];
		cloud->points[i].z = centerPoints[i][2];
	}

	pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
	std::vector<int> ptIdxByKNN(1);      //存储查询点近邻索引
	std::vector<float> ptKNN(1); 		 //存储近邻点对应距离平方
	kdtree.setInputCloud(cloud);//设置搜索空间
	int n = kdtree.nearestKSearch(using_point, 1, ptIdxByKNN, ptKNN);

	int index = stakeID_distance[ptIdxByKNN[0]][0] * 1000 + stakeID_distance[ptIdxByKNN[0]][1];

	int section_index = -1;
	for (int i = 0; i < stakeID_distance_section.size() - 1; i++)
	{
		if (index < (stakeID_distance_section[0][0] * 1000 + stakeID_distance_section[0][1]))
		{
			section_index = 0; break;
		}
		if (index > (stakeID_distance_section[i][0] * 1000 + stakeID_distance_section[i][1]) && index < (stakeID_distance_section[i + 1][0] * 1000 + stakeID_distance_section[i + 1][1]))
		{
			section_index = i + 1; break;
		}

	}
	if (section_index == -1)
	{
		QMessageBox::information(NULL, "Error", "请选择现有中桩点范围内的截面");
	}
    
    section_Index.insert(section_Index.begin() + section_index, ptIdxByKNN[0]);
    Vector3d temp_(stakeID_distance[ptIdxByKNN[0]][0], stakeID_distance[ptIdxByKNN[0]][1], 0);
    stakeID_distance_section.insert(stakeID_distance_section.begin() + section_index, temp_);
	if (ui->sectionLong->text() != NULL)
		sectionLong = (ui->sectionLong->text()).toDouble();//横断面长度(左)
	if (ui->sectionLong_2->text() != NULL)
		sectionLong2 = (ui->sectionLong_2->text()).toDouble();//横断面长度(右)
	vector<QVector3D> points;

	points = generateSingleSection(ptIdxByKNN[0], sectionLong, sectionLong2);

	MyCloudPtr newPcd;
	newPcd.reset(new MyCloud);

	for (int k = 0; k < points.size(); k++)
	{
		PointT P;
		P.x = points[k][0];
		P.y = points[k][1];
		P.z = points[k][2];
		newPcd->cloud->points.push_back(P);
	}

	newPcd->fileBaseName = to_string(mycloud_section.size());
	pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_center(new pcl::PointCloud<pcl::PointXYZ>);
	cloud_center->width = newPcd->cloud->size();
	cloud_center->height = 1;
	cloud_center->resize(newPcd->cloud->size());

	for (long i = 0; i < newPcd->cloud->size(); i++)
	{
		cloud_center->points[i].x = newPcd->cloud->points.at(i).x;
		cloud_center->points[i].y = newPcd->cloud->points.at(i).y;
		cloud_center->points[i].z = newPcd->cloud->points.at(i).z;
	}

	mycloud_vec.insert(mycloud_vec.begin() + section_index, newPcd);
	pcl::copyPointCloud(*newPcd->cloud, *cloud);
	kdtree.setInputCloud(cloud);        //设置搜索空间
	kdtree_vec.insert(kdtree_vec.begin() + section_index, kdtree);
	mycloud_section.insert(mycloud_section.begin() + section_index, cloud_center);

	Eigen::Vector3f normal, nor_cen;
    Eigen::Vector3d normal_;
    Vector6d nor_cen_;
	vector<key_point> key_pt;
	pcl::PointCloud<pcl::PointXYZ> keyCloud;
	normal[0] = float(centerPointNormal[ptIdxByKNN[0]][0]);
	normal[1] = float(centerPointNormal[ptIdxByKNN[0]][1]);
	normal[2] = float(centerPointNormal[ptIdxByKNN[0]][2]);

	normal_[0] = float(centerPointNormal[ptIdxByKNN[0]][0]);
	normal_[1] = float(centerPointNormal[ptIdxByKNN[0]][1]);
	normal_[2] = float(centerPointNormal[ptIdxByKNN[0]][2]);

	nor_cen[0] = float(centerPoints[ptIdxByKNN[0]][0]);
	nor_cen[1] = float(centerPoints[ptIdxByKNN[0]][1]);
	nor_cen[2] = float(centerPoints[ptIdxByKNN[0]][2]);

	nor_cen_[0] = float(centerPoints[ptIdxByKNN[0]][0]);
	nor_cen_[1] = float(centerPoints[ptIdxByKNN[0]][1]);
	nor_cen_[2] = float(centerPoints[ptIdxByKNN[0]][2]);

	getKeyPointsFromProfile(*mycloud_section[section_index], nor_cen, normal, key_pt, keyCloud);

    sectionNormal.insert(sectionNormal.begin() + section_index, normal_);
    sectionNormal_.insert(sectionNormal_.begin() + section_index, nor_cen_);
	key_pt_vec.insert(key_pt_vec.begin() + section_index, key_pt);
	sectionKeyCloud_vec.insert(sectionKeyCloud_vec.begin() + section_index, keyCloud);

    for (int i = 0; i < label_vec.size(); i++)
    {
        if (label_vec[i].pos[0] >= section_index)
            label_vec[i].pos[0] = label_vec[i].pos[0] + 1;
    }

	int i = section_index;
	for (int j = 0; j < sectionKeyCloud_vec[i].size(); j++)
	{
		pcl::PointXYZ pt;
		//pcl::PointCloud<pcl::PointXYZ> ptc;
		pt = sectionKeyCloud_vec[i][j];
		Eigen::Vector2f pos_;
		if ((centerPointNormal_left[ptIdxByKNN[0]][0] * (pt.x - nor_cen[0]) + centerPointNormal_left[i][1] * (pt.y - nor_cen[1])) > 0)
			pos_[1] = -sqrt((pt.x - nor_cen.x()) * (pt.x - nor_cen.x()) + (pt.y - nor_cen.y()) * (pt.y - nor_cen.y()));
		else
			pos_[1] = sqrt((pt.x - nor_cen.x()) * (pt.x - nor_cen.x()) + (pt.y - nor_cen.y()) * (pt.y - nor_cen.y()));
		pos_[0] = i;

		label_points temp_label;
		temp_label.point_3D.x() = pt.x;
		temp_label.point_3D.y() = pt.y;
		temp_label.point_3D.z() = pt.z;
		temp_label.pos = pos_;

		Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(temp_label.point_3D);

		temp_label.label_index = label_vec.size();

		QLabel* label = new QLabel(this->renderWidget_);

		label->setAttribute(Qt::WA_TranslucentBackground, true);
		temp_label.label_text = "特征点";
		label->setText(temp_label.label_text);
		label->move(label_Pos.x(), label_Pos.y());
		label->setGeometry(label_Pos.x(), label_Pos.y(), 150, 20);
		QFont font("Arial", 10);
		label->setFont(font);

		temp_label.label = label;
		label_vec.push_back(temp_label);
		label_vec_v.push_back(temp_label);

		feature_Points.push_back(pt);
	}
	if (trainCenterPt.size() > 0)
	{
		label_points temp_label;

		temp_label.point_3D.x() = trainCenterPt[section_Index[i]][0].x() - mycloud.offset.x();
		temp_label.point_3D.y() = trainCenterPt[section_Index[i]][0].y() - mycloud.offset.y();
		temp_label.point_3D.z() = trainCenterPt[section_Index[i]][0].z() - mycloud.offset.z();

		pcl::PointXYZ pt;
		pt.x = temp_label.point_3D.x();
		pt.y = temp_label.point_3D.y();
		pt.z = temp_label.point_3D.z();

		Eigen::Vector2f pos_;
		pos_[1] = -sqrt((pt.x - nor_cen.x()) * (pt.x - nor_cen.x()) + (pt.y - nor_cen.y()) * (pt.y - nor_cen.y()));
		pos_[0] = i;
		temp_label.pos = pos_;

		Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(temp_label.point_3D);

		temp_label.label_index = label_vec.size();
		QLabel* label = new QLabel(this->renderWidget_);

		label->setAttribute(Qt::WA_TranslucentBackground, true);
		temp_label.label_text = "左轨";
		label->setText(temp_label.label_text);
		label->move(label_Pos.x(), label_Pos.y());
		label->setGeometry(label_Pos.x(), label_Pos.y(), 150, 20);
		QFont font("Arial", 14);
		font.setBold(true);
		label->setStyleSheet("color:rgb(246,203,144)}");
		label->setFont(font);
		temp_label.label = label;
		label_vec.push_back(temp_label);
		label_vec_v.push_back(temp_label);

		key_point kp;
		kp.Name = "左轨"; kp.pt = pt;
		key_pt_vec[i].push_back(kp);
		sectionKeyCloud_vec[i].push_back(pt);
	}
	{
		label_points temp_label;
		temp_label.point_3D.x() = nor_cen[0];
		temp_label.point_3D.y() = nor_cen[1];
		temp_label.point_3D.z() = nor_cen[2];
		pcl::PointXYZ pt;
		pt.x = temp_label.point_3D.x();
		pt.y = temp_label.point_3D.y();
		pt.z = temp_label.point_3D.z();
		if (pt.z == 0)
		{
			pt.z = temp_label.point_3D.z() = mycloud_section[i]->points[1].z;
		}
		Eigen::Vector2f pos_;
		pos_[1] = 0;
		pos_[0] = i;
		temp_label.pos = pos_;
		Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(temp_label.point_3D);

		temp_label.label_index = label_vec.size();
		QLabel* label = new QLabel(this->renderWidget_);

		label->setAttribute(Qt::WA_TranslucentBackground, true);
		temp_label.label_text = "中桩";
		label->setText(temp_label.label_text);
		label->move(label_Pos.x(), label_Pos.y());
		label->setGeometry(label_Pos.x(), label_Pos.y(), 150, 20);

		QFont font("Arial", 14);
		font.setBold(true);
		label->setStyleSheet("color:rgb(246,203,144)}");
		label->setFont(font);

		temp_label.label = label;
		label_vec.push_back(temp_label);
		label_vec_v.push_back(temp_label);

		key_point kp;
		kp.Name = "中桩"; kp.pt = pt;
		key_pt_vec[i].push_back(kp);
		sectionKeyCloud_vec[i].push_back(pt);
	}
	if (trainCenterPt.size() > 0)
	{
		label_points temp_label;
		temp_label.point_3D.x() = trainCenterPt[section_Index[i]][1].x() - mycloud.offset.x();
		temp_label.point_3D.y() = trainCenterPt[section_Index[i]][1].y() - mycloud.offset.y();
		temp_label.point_3D.z() = trainCenterPt[section_Index[i]][1].z() - mycloud.offset.z();
		pcl::PointXYZ pt;
		pt.x = temp_label.point_3D.x();
		pt.y = temp_label.point_3D.y();
		pt.z = temp_label.point_3D.z();
		Eigen::Vector2f pos_;
		pos_[1] = sqrt((pt.x - nor_cen.x()) * (pt.x - nor_cen.x()) + (pt.y - nor_cen.y()) * (pt.y - nor_cen.y()));
		pos_[0] = i;
		temp_label.pos = pos_;

		Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(temp_label.point_3D);

		temp_label.label_index = label_vec.size();
		QLabel* label = new QLabel(this->renderWidget_);

		label->setAttribute(Qt::WA_TranslucentBackground, true);
		temp_label.label_text = "右轨";
		label->setText(temp_label.label_text);
		label->move(label_Pos.x(), label_Pos.y());
		label->setGeometry(label_Pos.x(), label_Pos.y(), 150, 20);
		QFont font("Arial", 14);
		font.setBold(true);
		label->setStyleSheet("color:rgb(246,203,144)}");
		label->setFont(font);
		temp_label.label = label;
		label_vec.push_back(temp_label);
		label_vec_v.push_back(temp_label);

		key_point kp;
		kp.Name = "右轨"; kp.pt = pt;
		key_pt_vec[i].push_back(kp);
		sectionKeyCloud_vec[i].push_back(pt);
	}

	for (int j = -3; j <= 3; j++)
	{
		label_points temp_label;
		double dis = j * 10;//偏距
		if (j == 0)
			continue;
		double k = -1 * sectionNormal[i][0] / (sectionNormal[i][1] + 0.0000000000000001);
		double apha = atan(k);


		temp_label.point_3D.x() = nor_cen[0] + dis * (-sectionNormal[i][1] / sqrt(sectionNormal[i][0] * sectionNormal[i][0] + sectionNormal[i][1] * sectionNormal[i][1]));
		temp_label.point_3D.y() = nor_cen[1] + dis * (sectionNormal[i][0] / sqrt(sectionNormal[i][0] * sectionNormal[i][0] + sectionNormal[i][1] * sectionNormal[i][1]));
		temp_label.point_3D.z() = nor_cen[2];

		pcl::PointXYZ pt;
		pt.x = temp_label.point_3D.x();
		pt.y = temp_label.point_3D.y();
		pt.z = temp_label.point_3D.z();
		if (pt.z == 0)
		{
			pt.z = temp_label.point_3D.z() = mycloud_section[i]->points[1].z;
		}
		Eigen::Vector2f pos_;
		pos_[1] = j*10;
		pos_[0] = i;
		temp_label.pos = pos_;

		Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(temp_label.point_3D);

		temp_label.label_index = label_vec.size();
		QLabel* label = new QLabel(this->renderWidget_);

		label->setAttribute(Qt::WA_TranslucentBackground, true);
		temp_label.label_text = QString::number(dis);
		label->setText(temp_label.label_text);
		label->move(label_Pos.x(), label_Pos.y());
		label->setGeometry(label_Pos.x(), label_Pos.y(), 150, 20);
		QFont font("Arial", 14);
		font.setBold(true);
		label->setStyleSheet("color:rgb(246,203,144)}");
		label->setFont(font);
		temp_label.label = label;
		label_vec.push_back(temp_label);
		label_vec_v.push_back(temp_label);

		key_point kp;
		kp.Name = MyTool::fromQString(temp_label.label_text); kp.pt = pt;
		key_pt_vec[i].push_back(kp);
		sectionKeyCloud_vec[i].push_back(pt);
	}

	label_vec_sec.insert(label_vec_sec.begin() + section_index, label_vec_v);


	for (int i = 0; i < mycloud_vec.size(); i++)
	{
		mycloud_vec[i]->fileBaseName = to_string(i + 1);
	}

    ui->comboBox_3->clear();
	emit comboBox_3_clear();
	int sections_num = 0;
	for (int i = 0; i < mycloud_vec.size(); i++)
	{
		std::cout << "mycloud_vec[i]->cloud->size():" << mycloud_vec[i]->cloud->size() << endl;
		if ((i + 1) % 15 == 0)
		{
			QString crossCloudName = tr("section") + QString::number((i + 1) - 15 + 1) + tr("-") + QString::number((i + 1));
			ui->comboBox_3->addItem(crossCloudName);
            emit comboBox_3_addItem(crossCloudName);
			sections_num++;
		}
	}
	if ((mycloud_vec.size() - sections_num * 15) != 0)
	{
		QString crossCloudName = tr("section") + QString::number(sections_num * 15 + 1) + tr("-") + QString::number(mycloud_vec.size());
		ui->comboBox_3->addItem(crossCloudName);
        emit comboBox_3_addItem(crossCloudName);
	}

	doSelectedSections();
}


void trainStation_::dis_local()
{
    int index = ui->comboBox_4->currentIndex();
    if (index == -1)
    {
        QMessageBox::information(NULL, "", "请首先设置里程！");
        return;
    }
   
    pcl::PointCloud<pcl::PointXYZ>::Ptr chain(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointXYZ cpt;
    for (int i = 0; i < centerPointChains[index].size(); i++)
    {
        cpt.x = centerPointChains[index][i].points[0];
        cpt.y = centerPointChains[index][i].points[1];
        cpt.z = centerPointChains[index][i].points[2];
        chain->push_back(cpt);
    }
    renderWidget_->addPoints(chain, "chain",255,0,0,10);

    renderWidget_->removeShape("temp_pc");
    bool ok;
    QString text = QInputDialog::getText(this, tr("里程定位"), tr("请输入定位里程："), QLineEdit::Normal, QString::number(0), &ok);
    double dis = text.toDouble();

	int num = 0;
	num = centerPoints.size();

	int section_refID = 0;
	double diff0 = abs((stakeID_distance_2[0][0] * 1000 + stakeID_distance_2[0][1]) - (dis));
	for (int i = breakPointID[index]; i < breakPointID[index+1]; i++)
	{
		double diff = abs((stakeID_distance_2[i][0] * 1000 + stakeID_distance_2[i][1]) - (dis));
		if (diff < diff0)
		{
			section_refID = i;
			diff0 = diff;
		}
	}

    pcl::PointXYZ pt = cloud_c[section_refID];
    
	pcl::PointCloud<pcl::PointXYZ>::Ptr pc(new pcl::PointCloud<pcl::PointXYZ>);
    pc->push_back(pt);
    renderWidget_->addPoints(pc, "temp_pc");
    renderWidget_->removeShape("chain");
    Eigen::Vector3f p(pt.x, pt.y, pt.z);
    renderWidget_->camera->setRotateCenter(p);

    QString circle_id = "temp_local_circle";
    float R = 0.2;
    drawCircle_temp(pt, R, circle_id);
}

void trainStation_::generateVerticalSection()//生成纵断面
{
    if (centerPoints.size() < 1)
        return;
    XG::modularFunction get2dBox;
    pcl::PointCloud<pcl::PointXYZ> cloud;
    vector<float> v;
    for (int i = 0; i < centerPoints.size(); i++)
    {
        pcl::PointXYZ p;
        p.x = centerPoints[i][0];
        p.y = centerPoints[i][1];
        p.z = 0;
        cloud.push_back(p);
    }
    get2dBox.box2d_bd(cloud, v);
    vector<float> vx;
    vector<float> vy;
    vx.push_back(v[0]);
    vx.push_back(v[0]);
    vx.push_back(v[1]);
    vx.push_back(v[1]);
    vy.push_back(v[3]);
    vy.push_back(v[2]);
    vy.push_back(v[2]);
    vy.push_back(v[3]);

    pcl::PointCloud<pcl::PointXYZ> cloud_box;
    vector<int>flags;
    vector<int>f_flags(mycloud.cloud->points.size(), 0);

#pragma omp parallel for
    for (int i = 0; i < mycloud.cloud->points.size(); i++)
    {
        if (get2dBox.pnpoly(4, vx, vy, mycloud.cloud->points[i].x, mycloud.cloud->points[i].y))
        {
            f_flags[i] = 1;
            //pcl::PointXYZ p;
            //p.x = mycloud.cloud->points[i].x;
            //p.y = mycloud.cloud->points[i].y;
            //p.z = 0;
            //cloud_box.push_back(p);
            //flags.push_back(i);
        }
    }

    for (int i = 0; i < mycloud.cloud->points.size(); i++)
    {
        if (f_flags[i] == 1)
        {
            flags.push_back(i);
            pcl::PointXYZ p;
            p.x = mycloud.cloud->points[i].x;
            p.y = mycloud.cloud->points[i].y;
            p.z = 0;
            cloud_box.push_back(p);
        }
    }






    pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
    std::vector<int> ptIdxByKNN(1);      //存储查询点近邻索引
    std::vector<float> ptKNN(1); 		 //存储近邻点对应距离平方
    kdtree.setInputCloud(cloud_box.makeShared());//设置搜索空间

    pcl::PointCloud<pcl::PointXYZRGBA> cloud_VerticalSection;
    for (int i = 0; i < cloud.size(); i++)
    {
        kdtree.nearestKSearch(cloud.points[i], 1, ptIdxByKNN, ptKNN);
        pcl::PointXYZRGBA p;
        p.x = mycloud.cloud->points[flags[ptIdxByKNN[0]]].x;
        p.y = mycloud.cloud->points[flags[ptIdxByKNN[0]]].y;
        p.z = mycloud.cloud->points[flags[ptIdxByKNN[0]]].z;
        p.r = 255;
        p.g = 105;
        p.b = 180;
        cloud_VerticalSection.push_back(p);
    }

    MyCloudPtr myCloud_ = std::make_shared<MyCloud>();
    myCloud_->points_num = cloud_VerticalSection.points.size();
    myCloud_->pointSize = 5;
    myCloud_->hasIntensity = false;
    myCloud_->hasRgb = true;
    myCloud_->hasMesh = false;
    myCloud_->hasoffset = true;
    myCloud_->offset.x() = mycloud.offset.x();
    myCloud_->offset.y() = mycloud.offset.y();
    myCloud_->offset.z() = mycloud.offset.z();
    myCloud_->cloud->resize(cloud_VerticalSection.points.size()); 
    myCloud_->haslabel = false;

    myCloud_->cloudScale.x = mycloud.cloudScale.x;
    myCloud_->cloudScale.y = mycloud.cloudScale.y;
    myCloud_->cloudScale.z = mycloud.cloudScale.z;

    int flag = rand() % 10;
    myCloud_->cloudId = mycloud.cloudId+"verticalSection"+ to_string(flag);
    myCloud_->fileBaseName = mycloud.fileBaseName+ "verticalSection" + to_string(flag);
    myCloud_->fileName = myCloud_->fileBaseName+".las";
    
    *myCloud_->cloud = cloud_VerticalSection;
    QString desktop_path = QStandardPaths::writableLocation(QStandardPaths::DesktopLocation);//获取桌面路径
    QString path_1 = desktop_path + "/cloud_VerticalSection.las"; //设置文件路径、名、格式
    QFileInfo path22(path_1);

    FileIO fo;

    fo.saveLAS(*myCloud_, path22, true);
    QMessageBox::information(NULL, "", "纵断面截取完成并保存于桌面！");
    //string path = "cloud_VerticalSection.pcd";
    //pcl::io::savePCDFileASCII(path, cloud_VerticalSection);
    emit showVerticalSection(myCloud_);
}

void trainStation_::openExistingTrainCenterPointsProject()
{
	renderWidget_->removeShape("left_train_points");
	renderWidget_->removeShape("right_train_points");
	renderWidget_->removeShape("center_train_points");
	trainCenterPt.clear();
	trainCenterPt_sample.clear();
	QString directoryName = QFileDialog::getExistingDirectory(
		this, tr("open"),         // 指定弹窗标题
		"./Data/"                        // 指定文件路径
	);                     // 指定读取的文件类型

	if (directoryName.isEmpty()) return;
	vector<vector<label_points>> exitingLabels;
	vector<vector<Vector3d>> exitingPtClouds;
	vector<vector<Vector3d>> sampleExitingPtClouds;
	vector<vector<double>> exitingSectionsProperty;
	/*string dir1 = "C:\\Users\\Administrator\\Desktop\\SectionResults_Files\\SectionsProject_File_RealTime";*/
	string dir1 = directoryName.toStdString();
	replace(dir1.begin(), dir1.end(), '/', '\\');
	/*vector<string>allPath = getFilesList(dir);*/
	vector<string> folder;
	getFolder(dir1, folder);
	cout << folder.size() << endl;
	for (int i = 0; i < folder.size(); i++)
		cout << folder[i] << endl;
	for (int i = 0; i < folder[i].size(); i++)
	{
		if (folder[i] == "TrainCenterPt_RealTime")
		{
			string directoryPath = directoryName.toStdString();
			replace(directoryPath.begin(), directoryPath.end(), '/', '\\');
			string dir1 = directoryPath + "\\" + folder[i];
			vector<string>allPath = getFilesList(dir1);
			vector<int> filenames;
			for (int j = 0; j < allPath.size(); j++)
			{
				string dir = allPath[j];
				string::size_type iPos = dir.find_last_of('\\') + 1;
				string filename = dir.substr(iPos, dir.length() - iPos);
				string name = filename.substr(0, filename.rfind("."));
				filenames.push_back(atoi(name.c_str()));
			}
			sort(filenames.begin(), filenames.end());
			for (int i = 0; i < filenames.size(); i++)
			{

				string filePath = dir1 + "\\" + to_string(filenames[i]) + ".txt";
				QString fileName = QString::fromStdString(filePath);
				if (fileName.isEmpty()) return;
				std::string f = fileName.toStdString();
				ifstream inf;     //用ifstream类定义输入对象
				string line, s;
				inf.open(f);  //注意输出流要先打开文件！！！

				while (getline(inf, line)) //获取一行内容
				{
					vector<Vector3d> exitingPtCloud;
					istringstream stream(line);
					int i = 0;
					vector<double> Pt;
					while (stream >> s)
					{
						i++;
						double id = stod(s);
						Pt.push_back(id);
					}
					Vector3d point;
					point[0] = Pt[0] - mycloud.offset.x();
					point[1] = Pt[1] - mycloud.offset.y();
					point[2] = Pt[2] - mycloud.offset.z();
					exitingPtCloud.push_back(point);
					point[0] = Pt[3] - mycloud.offset.x();
					point[1] = Pt[4] - mycloud.offset.y();
					point[2] = Pt[5] - mycloud.offset.z();
					exitingPtCloud.push_back(point);
					point[0] = Pt[6] - mycloud.offset.x();
					point[1] = Pt[7] - mycloud.offset.y();
					point[2] = Pt[8] - mycloud.offset.z();
					exitingPtCloud.push_back(point);

					trainCenterPt.push_back(exitingPtCloud);
					Pt.clear();
					exitingPtCloud.clear();
				}
				inf.close();

			}
		}

		if (folder[i] == "SampleTrainCenterPt_RealTime")
		{
			string directoryPath = directoryName.toStdString();
			replace(directoryPath.begin(), directoryPath.end(), '/', '\\');
			string dir1 = directoryPath + "\\" + folder[i];
			vector<string>allPath = getFilesList(dir1);
			vector<int> filenames;
			for (int j = 0; j < allPath.size(); j++)
			{
				string dir = allPath[j];
				string::size_type iPos = dir.find_last_of('\\') + 1;
				string filename = dir.substr(iPos, dir.length() - iPos);
				string name = filename.substr(0, filename.rfind("."));
				filenames.push_back(atoi(name.c_str()));
			}
			sort(filenames.begin(), filenames.end());
			for (int i = 0; i < filenames.size(); i++)
			{
				string filePath = dir1 + "\\" + to_string(filenames[i]) + ".txt";
				QString fileName = QString::fromStdString(filePath);
				if (fileName.isEmpty()) return;
				std::string f = fileName.toStdString();
				ifstream inf;     //用ifstream类定义输入对象
				string line, s;
				inf.open(f);  //注意输出流要先打开文件！！！

				while (getline(inf, line)) //获取一行内容
				{
					vector<Vector3d> exitingPtCloud;
					istringstream stream(line);
					int i = 0;
					vector<double> Pt;
					while (stream >> s)
					{
						i++;
						double id = stod(s);
						Pt.push_back(id);
					}
					Vector3d point;
					point[0] = Pt[0] - mycloud.offset.x();
					point[1] = Pt[1] - mycloud.offset.y();
					point[2] = Pt[2] - mycloud.offset.z();
					exitingPtCloud.push_back(point);
					point[0] = Pt[3] - mycloud.offset.x();
					point[1] = Pt[4] - mycloud.offset.y();
					point[2] = Pt[5] - mycloud.offset.z();
					exitingPtCloud.push_back(point);
					point[0] = Pt[6] - mycloud.offset.x();
					point[1] = Pt[7] - mycloud.offset.y();
					point[2] = Pt[8] - mycloud.offset.z();
					exitingPtCloud.push_back(point);

					trainCenterPt_sample.push_back(exitingPtCloud);
					Pt.clear();
					exitingPtCloud.clear();
				}
				inf.close();
			}
		}
	}

	pcl::PointCloud<pcl::PointXYZ>::Ptr left_train_pcd_(new pcl::PointCloud<pcl::PointXYZ>);
	pcl::PointCloud<pcl::PointXYZ>::Ptr right_train_pcd_(new pcl::PointCloud<pcl::PointXYZ>);
	pcl::PointCloud<pcl::PointXYZ>::Ptr center_train_pcd_(new pcl::PointCloud<pcl::PointXYZ>);
	for (int i = 0; i < trainCenterPt_sample.size(); i++)
	{
		pcl::PointXYZ p;
		p.x = trainCenterPt_sample[i][0][0];
		p.y = trainCenterPt_sample[i][0][1];
		p.z = trainCenterPt_sample[i][0][2];
		left_train_pcd_->push_back(p);
		p.x = trainCenterPt_sample[i][1][0];
		p.y = trainCenterPt_sample[i][1][1];
		p.z = trainCenterPt_sample[i][1][2];
		right_train_pcd_->push_back(p);
		p.x = trainCenterPt_sample[i][2][0];
		p.y = trainCenterPt_sample[i][2][1];
		p.z = trainCenterPt_sample[i][2][2];
		center_train_pcd_->push_back(p);
	}
	renderWidget_->addPoints(left_train_pcd_, "left_train_points", 255, 0, 0, 10);
	renderWidget_->addPoints(right_train_pcd_, "right_train_points", 255, 0, 0, 10);
	renderWidget_->addPoints(center_train_pcd_, "center_train_points", 0, 255, 0, 10);
}

void trainStation_::dxfProfileOutput()//纵断面DXF输出
{
    cad = new CAD(this);
    cad->show();//这里显示编辑特征点的窗口
}

void trainStation_::dxfOutput()//平面DXF输出
{
    //MyCloud mycloud_c;

    //QString fileName = QFileDialog::getOpenFileName(
    //    this, tr("open"),         // 指定弹窗标题
    //    "./Data/",                        // 指定文件路径
    //    tr("*.txt"));                     // 指定读取的文件类型

    //if (fileName.isEmpty()) return;
    //std::string f = fileName.toStdString();
    //ifstream inf;     //用ifstream类定义输入对象
    //string line, s;
    //inf.open(f);  //注意输出流要先打开文件！！！

    //vector<Eigen::Vector3d> points_raw;

    //while (getline(inf, line)) //获取一行内容
    //{
    //    istringstream stream(line);
    //    vector<double> p;
    //    int i_num = 0;
    //    vector<double> vec;
    //    Vector3d centerPt;
    //    Vector3d stakeId;
    //    while (stream >> s)
    //    {
    //        i_num++;
    //        if (i_num == 1)
    //        {
    //            extractFiguresFromStr2Vec(s, vec);
    //            stakeId[0] = vec[0];
    //            stakeId[1] = vec[1];
    //        }
    //        if (i_num == 2)
    //        {
    //            long double id = stod(s);
    //            centerPt[0] = id;
    //        }
    //        if (i_num == 3)
    //        {
    //            long double id = stod(s);
    //            centerPt[1] = id;
    //        }
    //        centerPt[2] = 0;
    //    }
    //    stakeID_distance_2.push_back(stakeId);
    //    points_raw.push_back(centerPt);
    //}
    //inf.close();

    //for (int i = 0; i < points_raw.size(); i++)//xyz均需去中心化
    //{
    //    pcl::PointXYZRGBA p;
    //    p.x = points_raw[i][0]- int(points_raw[0][0]);
    //    p.y = points_raw[i][1]- int(points_raw[0][1]);
    //    p.z = points_raw[i][2];
    //    mycloud_c.cloud->points.push_back(p);
    //}

    MyCloudPtr cloud = std::make_shared<MyCloud>();
    /*cloud->fileBaseName = mycloud_c.fileBaseName;
    cloud->cloud = mycloud_c.cloud;
    cloud->offset.x() = double(int(points_raw[0][0]));
    cloud->offset.y() = double(int(points_raw[0][1]));
    cloud->toPointCloudGL();*/


    alignmentOutput = new AlignmentOutput(cloud, stakeID_distance_2, this);
    subRenderWidget_Alignment = new RenderWidget(alignmentOutput);
    alignmentOutput->show();//这里显示编辑特征点的窗口

    alignmentOutput->setContentWidget(subRenderWidget_Alignment);
    alignmentOutput->hide();//这里显示编辑特征点的窗口
    alignmentOutput->show();//这里显示编辑特征点的窗口
}