#include "AlignmentOutput.h"
#include <iomanip>
#include <CloudViewer.h>
#include "mainwindow.h"
#include <ddeml.h>

#pragma execution_character_set("utf-8")  // 确保编译器正确处理

// 通过两点坐标计算方向角（弧度）
inline double  calculateTangentAngle(double X1, double Y1, double X2, double Y2) {
    return atan2(Y2 - Y1, X2 - X1); // 使用atan2自动处理象限
}

// 计算两点间距离
inline double distance(const Point1& p1, const Point1& p2) {
    return std::hypot(p2.x - p1.x, p2.y - p1.y);
}

// 生成回旋线段（修正版）
inline std::vector<Point1> generateClothoid(
    double A, const Point1& start, const Point1& dir,
    double L, bool isRightTurn, double step = 0.5)
{
    std::vector<Point1> curve;
    const double sqrt_pi_2 = sqrt(M_PI / 2);
    const double dir_sign = isRightTurn ? 1.0 : -1.0; // 方向系数

    for (double l = 0; l < L; l += step) {
        double t = l / (A * sqrt_pi_2);  // 参数标准化
        double C, S;
        //fresnel(t, C, S);

        //// 回旋线局部坐标
        //double x = A * sqrt_pi_2 * C;
        //double y = dir_sign * A * sqrt_pi_2 * S;

        /*std::cout << "t:" << t << "C:" << C << "S:" << S << endl;*/
        //// 小参数近似
        /*if (t < 1e-6) {*/
        double x = l - pow(l, 5) / (40 * pow(A, 4));
        double y = dir_sign * (pow(l, 3) / (6 * A * A) - pow(l, 7) / (336 * pow(A, 6)));
        /*}*/

        // 坐标变换
        Point1 p;
        p.x = start.x + x * dir.x - y * dir.y;
        p.y = start.y + x * dir.y + y * dir.x;

        //std::cout << p.x << "   " << p.y << endl;
        curve.push_back(p);
    }

    double t = L / (A * sqrt_pi_2);  // 参数标准化
    double C, S;
    //fresnel(t, C, S);

    //// 回旋线局部坐标
    //double x = A * sqrt_pi_2 * C;
    //double y = dir_sign * A * sqrt_pi_2 * S;

    //std::cout << "t:" << t << "C:" << C << "S:" << S << endl;
    ////// 小参数近似
    //if (t < 1e-6) {
    double x = L - pow(L, 5) / (40 * pow(A, 4));
    double y = dir_sign * (pow(L, 3) / (6 * A * A) - pow(L, 7) / (336 * pow(A, 6)));
    /*}*/

    // 坐标变换
    Point1 p;
    p.x = start.x + x * dir.x - y * dir.y;
    p.y = start.y + x * dir.y + y * dir.x;

    //std::cout << p.x << "   " << p.y << endl;
    curve.push_back(p);

    return curve;
}

AlignmentOutput::AlignmentOutput(MyCloudPtr mycloud_, vector<Vector3d> stakeID_distance_2, QWidget* parent)
    : QDialog(parent)
    , ui(new Ui::AlignmentOutputClass())
{
    ui->setupUi(this);
    
    this->setWindowFlags(Qt::Dialog | Qt::WindowMinimizeButtonHint | Qt::WindowMaximizeButtonHint | Qt::WindowCloseButtonHint);

    railwayThread = new A_railwayAlignmentsParExtractProgress(this);
    ReRailwayThread = new A_ReRailwayAlignmentsParExtractProgress(this);
    dlg = new WidgetProgress(this);

    connect(railwayThread, &A_railwayAlignmentsParExtractProgress::progress, this, &AlignmentOutput::updateRailwayAlignmentsExtractProgress);

    this->mycloud = mycloud_;
    this->stakeID_distance_2 = stakeID_distance_2;
    this->stakeID_distance = stakeID_distance_2;

    ui->comboBox_2->setEnabled(true);
    ui->lineEdit_7->setReadOnly(false);  // 允许编辑

    //connect(m_trainStation, &trainStation_::emitTrainPoints, this, &AlignmentOutput::getTrainPointsAndStakeId);
    connect(ui->pushButton_10, &QPushButton::clicked, this, &AlignmentOutput::readData);//导入数据
    connect(ui->pushButton_9, &QPushButton::clicked, this, &AlignmentOutput::startFitting);//线形拟合
    connect(ui->pushButton_3, &QPushButton::clicked, this, &AlignmentOutput::inputStakePoint);//导入插旗属性表
    connect(ui->pushButton_6, &QPushButton::clicked, this, &AlignmentOutput::saveDxf);//保存为dxf
    connect(ui->pushButton_11, &QPushButton::clicked, this, &AlignmentOutput::saveMdb);//保存表格到MDB
    connect(ui->pushButton_7, &QPushButton::clicked, this, &AlignmentOutput::deleteProperty);//删除属性
    connect(ui->pushButton_8, &QPushButton::clicked, this, &AlignmentOutput::clearProperty);//清除属性
    connect(ui->pushButton_4, &QPushButton::clicked, this, &AlignmentOutput::dis_loc);//里程定位
    connect(ui->pushButton_5, &QPushButton::clicked, this, &AlignmentOutput::addProperty);//添加属性
}

AlignmentOutput::~AlignmentOutput()
{
    delete ui;
}

long AlignmentOutput::ccltNearestPointIndex(const Vector3d& ref_point, const vector<Vector3d>& curve)
{
    long pos = 0;
    double least_distance = (ref_point(0) - curve[0](0)) * (ref_point(0) - curve[0](0))
        + (ref_point(1) - curve[0](1)) * (ref_point(1) - curve[0](1));

    for (long i = 1; i < curve.size(); ++i)
    {
        double distance = (ref_point(0) - curve[i](0)) * (ref_point(0) - curve[i](0))
            + (ref_point(1) - curve[i](1)) * (ref_point(1) - curve[i](1));
        if (distance <= least_distance)
        {
            least_distance = distance;
            pos = i;
        }
    }
    return pos;
}

// 分割字符串函数
std::vector<std::string> AlignmentOutput::splitString(const std::string& str, char delimiter) {
    std::vector<std::string> tokens;
    std::string token;
    std::istringstream tokenStream(str);
    while (std::getline(tokenStream, token, delimiter)) {
        if (!token.empty()) {
            tokens.push_back(token);
        }
    }
    return tokens;
}

//bool AlignmentOutput::importSpaceDelimitedTxtToMdb(const std::string& txtPath, const std::string& mdbPath) {

    //SQLHENV env = SQL_NULL_HENV;
    //SQLHDBC dbc = SQL_NULL_HDBC;
    //SQLHSTMT stmt = SQL_NULL_HSTMT;
    //SQLRETURN ret;

    //// 1. 分配环境句柄
    //if (SQLAllocHandle(SQL_HANDLE_ENV, SQL_NULL_HANDLE, &env) != SQL_SUCCESS) {
    //    std::cerr << "Error allocating environment handle" << std::endl;
    //    return false;
    //}

    //// 2. 设置ODBC版本
    //SQLSetEnvAttr(env, SQL_ATTR_ODBC_VERSION, (void*)SQL_OV_ODBC3, 0);

    //// 3. 分配连接句柄
    //if (SQLAllocHandle(SQL_HANDLE_DBC, env, &dbc) != SQL_SUCCESS) {
    //    std::cerr << "Error allocating connection handle" << std::endl;
    //    SQLFreeHandle(SQL_HANDLE_ENV, env);
    //    return false;
    //}

    //// 4. 连接字符串
    //std::string connStr = "DRIVER={Microsoft Access Driver (*.mdb, *.accdb)};DBQ=" + mdbPath + ";";

    //// 5. 连接到数据库
    //ret = SQLDriverConnect(dbc, NULL,
    //    (SQLCHAR*)connStr.c_str(), SQL_NTS,
    //    NULL, 0, NULL,
    //    SQL_DRIVER_COMPLETE);

    //if (!SQL_SUCCEEDED(ret)) {
    //    SQLCHAR sqlState[1024] = { 0 };
    //    SQLCHAR message[1024] = { 0 };
    //    SQLSMALLINT length;
    //    SQLError(SQL_NULL_HENV, dbc, SQL_NULL_HSTMT, sqlState, NULL, message, sizeof(message), &length);
    //    std::cerr << "Connection failed: " << message << std::endl;
    //    SQLFreeHandle(SQL_HANDLE_DBC, dbc);
    //    SQLFreeHandle(SQL_HANDLE_ENV, env);
    //    return false;
    //}

    //// 6. 创建表
    //if (SQLAllocHandle(SQL_HANDLE_STMT, dbc, &stmt) != SQL_SUCCESS) {
    //    std::cerr << "Error allocating statement handle" << std::endl;
    //    SQLDisconnect(dbc);
    //    SQLFreeHandle(SQL_HANDLE_DBC, dbc);
    //    SQLFreeHandle(SQL_HANDLE_ENV, env);
    //    return false;
    //}

    //// 先读取第一行确定列数
    //std::ifstream file(txtPath);
    //std::string firstLine;
    //if (!std::getline(file, firstLine)) {
    //    std::cerr << "Error reading TXT file or file is empty" << std::endl;
    //    SQLFreeHandle(SQL_HANDLE_STMT, stmt);
    //    SQLDisconnect(dbc);
    //    SQLFreeHandle(SQL_HANDLE_DBC, dbc);
    //    SQLFreeHandle(SQL_HANDLE_ENV, env);
    //    return false;
    //}

    //// 分割第一行获取列数
    //auto columns = splitString(firstLine, ' ');
    //int colCount = columns.size();

    //// 创建表SQL
    //std::string createTableSQL = "CREATE TABLE ImportedData (ID AUTOINCREMENT PRIMARY KEY";
    //for (int i = 0; i < colCount; ++i) {
    //    createTableSQL += ", COLUMN" + std::to_string(i + 1) + " TEXT";
    //}
    //createTableSQL += ")";

    //// 执行创建表
    //if (SQLExecDirect(stmt, (SQLCHAR*)createTableSQL.c_str(), SQL_NTS) != SQL_SUCCESS) {
    //    SQLCHAR sqlState[1024] = { 0 };
    //    SQLCHAR message[1024] = { 0 };
    //    SQLSMALLINT length;
    //    SQLError(SQL_NULL_HENV, dbc, stmt, sqlState, NULL, message, sizeof(message), &length);
    //    std::cerr << "Error creating table: " << message << std::endl;
    //    SQLFreeHandle(SQL_HANDLE_STMT, stmt);
    //    SQLDisconnect(dbc);
    //    SQLFreeHandle(SQL_HANDLE_DBC, dbc);
    //    SQLFreeHandle(SQL_HANDLE_ENV, env);
    //    return false;
    //}

    //// 准备插入语句
    //std::string insertSQL = "INSERT INTO ImportedData (";
    //for (int i = 0; i < colCount; ++i) {
    //    if (i != 0) insertSQL += ", ";
    //    insertSQL += "COLUMN" + std::to_string(i + 1);
    //}
    //insertSQL += ") VALUES (";
    //for (int i = 0; i < colCount; ++i) {
    //    if (i != 0) insertSQL += ", ";
    //    insertSQL += "?";
    //}
    //insertSQL += ")";

    //SQLFreeHandle(SQL_HANDLE_STMT, stmt);
    //if (SQLAllocHandle(SQL_HANDLE_STMT, dbc, &stmt) != SQL_SUCCESS) {
    //    std::cerr << "Error allocating statement handle for insert" << std::endl;
    //    SQLDisconnect(dbc);
    //    SQLFreeHandle(SQL_HANDLE_DBC, dbc);
    //    SQLFreeHandle(SQL_HANDLE_ENV, env);
    //    return false;
    //}

    //if (SQLPrepare(stmt, (SQLCHAR*)insertSQL.c_str(), SQL_NTS) != SQL_SUCCESS) {
    //    SQLCHAR sqlState[1024] = { 0 };
    //    SQLCHAR message[1024] = { 0 };
    //    SQLSMALLINT length;
    //    SQLError(SQL_NULL_HENV, dbc, stmt, sqlState, NULL, message, sizeof(message), &length);
    //    std::cerr << "Error preparing insert statement: " << message << std::endl;
    //    SQLFreeHandle(SQL_HANDLE_STMT, stmt);
    //    SQLDisconnect(dbc);
    //    SQLFreeHandle(SQL_HANDLE_DBC, dbc);
    //    SQLFreeHandle(SQL_HANDLE_ENV, env);
    //    return false;
    //}

    //// 绑定参数
    //std::vector<SQLLEN> cbCols(colCount, SQL_NTS);
    //std::vector<std::string> colValues(colCount);
    //for (int i = 0; i < colCount; ++i) {
    //    if (SQLBindParameter(stmt, i + 1, SQL_PARAM_INPUT, SQL_C_CHAR, SQL_VARCHAR,
    //        255, 0, (SQLCHAR*)colValues[i].c_str(), 0, &cbCols[i]) != SQL_SUCCESS) {
    //        std::cerr << "Error binding parameter " << i + 1 << std::endl;
    //        SQLFreeHandle(SQL_HANDLE_STMT, stmt);
    //        SQLDisconnect(dbc);
    //        SQLFreeHandle(SQL_HANDLE_DBC, dbc);
    //        SQLFreeHandle(SQL_HANDLE_ENV, env);
    //        return false;
    //    }
    //}

    //// 重新读取文件并插入数据
    //file.clear();
    //file.seekg(0);
    //std::string line;
    //int lineNum = 0;

    //while (std::getline(file, line)) {
    //    lineNum++;
    //    auto values = splitString(line, ' ');

    //    if (values.size() != colCount) {
    //        std::cerr << "Line " << lineNum << " has " << values.size()
    //            << " columns, expected " << colCount << ". Skipping." << std::endl;
    //        continue;
    //    }

    //    // 设置参数值
    //    for (int i = 0; i < colCount; ++i) {
    //        colValues[i] = values[i];
    //        cbCols[i] = values[i].length();
    //    }

    //    // 执行插入
    //    if (SQLExecute(stmt) != SQL_SUCCESS) {
    //        SQLCHAR sqlState[1024] = { 0 };
    //        SQLCHAR message[1024] = { 0 };
    //        SQLSMALLINT length;
    //        SQLError(SQL_NULL_HENV, dbc, stmt, sqlState, NULL, message, sizeof(message), &length);
    //        std::cerr << "Error inserting line " << lineNum << ": " << message << std::endl;
    //        continue;
    //    }
    //}

    //std::cout << "Successfully imported " << (lineNum - 1) << " rows" << std::endl;

    //// 清理资源
    //SQLFreeHandle(SQL_HANDLE_STMT, stmt);
    //SQLDisconnect(dbc);
    //SQLFreeHandle(SQL_HANDLE_DBC, dbc);
    //SQLFreeHandle(SQL_HANDLE_ENV, env);

    //return true;
//}


bool AlignmentOutput::importSpaceDelimitedTxtToMdb(const std::string& txtPath, const std::string& mdbPath, const std::string& excelName) {
    SQLHENV env = SQL_NULL_HENV;
    SQLHDBC dbc = SQL_NULL_HDBC;
    SQLHSTMT stmt = SQL_NULL_HSTMT;
    SQLRETURN ret;

    // 1. 分配环境句柄
    if (SQLAllocHandle(SQL_HANDLE_ENV, SQL_NULL_HANDLE, &env) != SQL_SUCCESS) {
        std::cerr << "Error allocating environment handle" << std::endl;
        return false;
    }

    // 2. 设置ODBC版本
    SQLSetEnvAttr(env, SQL_ATTR_ODBC_VERSION, (void*)SQL_OV_ODBC3, 0);

    // 3. 分配连接句柄
    if (SQLAllocHandle(SQL_HANDLE_DBC, env, &dbc) != SQL_SUCCESS) {
        std::cerr << "Error allocating connection handle" << std::endl;
        SQLFreeHandle(SQL_HANDLE_ENV, env);
        return false;
    }

    // 4. 连接字符串 - 添加Charset设置
    std::string connStr = "DRIVER={Microsoft Access Driver (*.mdb, *.accdb)};DBQ=" + mdbPath + ";Charset=UTF-8;";

    // 5. 连接到数据库
    ret = SQLDriverConnect(dbc, NULL,
        (SQLCHAR*)connStr.c_str(), SQL_NTS,
        NULL, 0, NULL,
        SQL_DRIVER_COMPLETE);

    if (!SQL_SUCCEEDED(ret)) {
        SQLCHAR sqlState[1024] = { 0 };
        SQLCHAR message[1024] = { 0 };
        SQLSMALLINT length;
        SQLError(SQL_NULL_HENV, dbc, SQL_NULL_HSTMT, sqlState, NULL, message, sizeof(message), &length);
        std::cerr << "Connection failed: " << message << std::endl;
        SQLFreeHandle(SQL_HANDLE_DBC, dbc);
        SQLFreeHandle(SQL_HANDLE_ENV, env);
        return false;
    }

    // 6. 更可靠的检查表是否存在的方法
    if (SQLAllocHandle(SQL_HANDLE_STMT, dbc, &stmt) != SQL_SUCCESS) {
        std::cerr << "Error allocating statement handle" << std::endl;
        SQLDisconnect(dbc);
        SQLFreeHandle(SQL_HANDLE_DBC, dbc);
        SQLFreeHandle(SQL_HANDLE_ENV, env);
        return false;
    }

    // 更安全的方法检查表是否存在
    std::string checkTableSQL = "SELECT 1 FROM "+ excelName +" WHERE 1 = 0";
    ret = SQLExecDirect(stmt, (SQLCHAR*)checkTableSQL.c_str(), SQL_NTS);

    if (ret == SQL_SUCCESS || ret == SQL_SUCCESS_WITH_INFO) {
        // 表存在，删除它
        SQLFreeHandle(SQL_HANDLE_STMT, stmt);
        if (SQLAllocHandle(SQL_HANDLE_STMT, dbc, &stmt) != SQL_SUCCESS) {
            std::cerr << "Error allocating statement handle for drop table" << std::endl;
            SQLDisconnect(dbc);
            SQLFreeHandle(SQL_HANDLE_DBC, dbc);
            SQLFreeHandle(SQL_HANDLE_ENV, env);
            return false;
        }

        std::string dropTableSQL = "DROP TABLE "+ excelName;
        if (SQLExecDirect(stmt, (SQLCHAR*)dropTableSQL.c_str(), SQL_NTS) != SQL_SUCCESS) {
            SQLCHAR sqlState[1024] = { 0 };
            SQLCHAR message[1024] = { 0 };
            SQLSMALLINT length;
            SQLError(SQL_NULL_HENV, dbc, stmt, sqlState, NULL, message, sizeof(message), &length);
            std::cerr << "Error dropping table: " << message << std::endl;
            SQLFreeHandle(SQL_HANDLE_STMT, stmt);
            SQLDisconnect(dbc);
            SQLFreeHandle(SQL_HANDLE_DBC, dbc);
            SQLFreeHandle(SQL_HANDLE_ENV, env);
            return false;
        }
        std::cout << "Existing table 'ImportedData' dropped successfully." << std::endl;
    }
    SQLFreeHandle(SQL_HANDLE_STMT, stmt);

    // 7. 读取第一行确定列数
    std::ifstream file(txtPath);
    if (!file.is_open()) {
        std::cerr << "Error opening TXT file: " << txtPath << std::endl;
        SQLDisconnect(dbc);
        SQLFreeHandle(SQL_HANDLE_DBC, dbc);
        SQLFreeHandle(SQL_HANDLE_ENV, env);
        return false;
    }

    std::string firstLine;
    if (!std::getline(file, firstLine)) {
        std::cerr << "Error reading TXT file or file is empty" << std::endl;
        file.close();
        SQLDisconnect(dbc);
        SQLFreeHandle(SQL_HANDLE_DBC, dbc);
        SQLFreeHandle(SQL_HANDLE_ENV, env);
        return false;
    }

    // 分割第一行获取列数
    auto columns = splitString(firstLine, ' ');
    int colCount = columns.size();

    // 8. 创建新表 - 使用更简单的表结构先测试
    if (SQLAllocHandle(SQL_HANDLE_STMT, dbc, &stmt) != SQL_SUCCESS) {
        std::cerr << "Error allocating statement handle for create table" << std::endl;
        file.close();
        SQLDisconnect(dbc);
        SQLFreeHandle(SQL_HANDLE_DBC, dbc);
        SQLFreeHandle(SQL_HANDLE_ENV, env);
        return false;
    }

    // 先尝试创建简单表
    std::string createTableSQL = "CREATE TABLE "+ excelName +" (ID COUNTER PRIMARY KEY";
    for (int i = 0; i < colCount; ++i) {
        createTableSQL += ", COLUMN" + std::to_string(i + 1) + " TEXT(255)";
    }
    createTableSQL += ")";

    if (SQLExecDirect(stmt, (SQLCHAR*)createTableSQL.c_str(), SQL_NTS) != SQL_SUCCESS) {
        SQLCHAR sqlState[1024] = { 0 };
        SQLCHAR message[1024] = { 0 };
        SQLSMALLINT length;
        SQLError(SQL_NULL_HENV, dbc, stmt, sqlState, NULL, message, sizeof(message), &length);
        std::cerr << "Error creating table: " << message << std::endl;
        std::cerr << "SQL: " << createTableSQL << std::endl; // 输出SQL语句用于调试
        SQLFreeHandle(SQL_HANDLE_STMT, stmt);
        file.close();
        SQLDisconnect(dbc);
        SQLFreeHandle(SQL_HANDLE_DBC, dbc);
        SQLFreeHandle(SQL_HANDLE_ENV, env);
        return false;
    }
    std::cout << "Table 'ImportedData' created successfully." << std::endl;
    SQLFreeHandle(SQL_HANDLE_STMT, stmt);

    // 9. 准备插入语句
    if (SQLAllocHandle(SQL_HANDLE_STMT, dbc, &stmt) != SQL_SUCCESS) {
        std::cerr << "Error allocating statement handle for insert" << std::endl;
        SQLDisconnect(dbc);
        SQLFreeHandle(SQL_HANDLE_DBC, dbc);
        SQLFreeHandle(SQL_HANDLE_ENV, env);
        return false;
    }

    std::string insertSQL = "INSERT INTO "+ excelName +" (";
    for (int i = 0; i < colCount; ++i) {
        if (i != 0) insertSQL += ", ";
        insertSQL += "COLUMN" + std::to_string(i + 1);
    }
    insertSQL += ") VALUES (";
    for (int i = 0; i < colCount; ++i) {
        if (i != 0) insertSQL += ", ";
        insertSQL += "?";
    }
    insertSQL += ")";

    if (SQLPrepare(stmt, (SQLCHAR*)insertSQL.c_str(), SQL_NTS) != SQL_SUCCESS) {
        SQLCHAR sqlState[1024] = { 0 };
        SQLCHAR message[1024] = { 0 };
        SQLSMALLINT length;
        SQLError(SQL_NULL_HENV, dbc, stmt, sqlState, NULL, message, sizeof(message), &length);
        std::cerr << "Error preparing insert statement: " << message << std::endl;
        SQLFreeHandle(SQL_HANDLE_STMT, stmt);
        SQLDisconnect(dbc);
        SQLFreeHandle(SQL_HANDLE_DBC, dbc);
        SQLFreeHandle(SQL_HANDLE_ENV, env);
        return false;
    }

    // 10. 绑定参数
    std::vector<SQLLEN> cbCols(colCount, SQL_NTS);
    std::vector<std::string> colValues(colCount);
    for (int i = 0; i < colCount; ++i) {
        if (SQLBindParameter(stmt, i + 1, SQL_PARAM_INPUT, SQL_C_CHAR, SQL_VARCHAR,
            255, 0, (SQLCHAR*)colValues[i].c_str(), 0, &cbCols[i]) != SQL_SUCCESS) {
            std::cerr << "Error binding parameter " << i + 1 << std::endl;
            SQLFreeHandle(SQL_HANDLE_STMT, stmt);
            SQLDisconnect(dbc);
            SQLFreeHandle(SQL_HANDLE_DBC, dbc);
            SQLFreeHandle(SQL_HANDLE_ENV, env);
            return false;
        }
    }
    
    // 11. 重新读取文件并插入数据
    // 重新读取文件并插入数据 - 修正版本
    file.clear();
    file.seekg(0, std::ios::beg); // 确保回到文件开头

    std::string line;
    int lineNum = 0;
    int successCount = 0;

    // 准备列值存储
     // 在确定列数后初始化
    colValues.resize(colCount);
    cbCols.assign(colCount, SQL_NTS);

    // 重新绑定参数，确保使用最新的指针
    for (int i = 0; i < colCount; ++i) {
        if (SQLBindParameter(stmt, i + 1, SQL_PARAM_INPUT, SQL_C_CHAR, SQL_VARCHAR,
            255, 0, (SQLCHAR*)colValues[i].c_str(), colValues[i].capacity(), &cbCols[i]) != SQL_SUCCESS) {
            std::cerr << "Error re-binding parameter " << i + 1 << std::endl;
            SQLFreeHandle(SQL_HANDLE_STMT, stmt);
            SQLDisconnect(dbc);
            SQLFreeHandle(SQL_HANDLE_DBC, dbc);
            SQLFreeHandle(SQL_HANDLE_ENV, env);
            file.close();
            return false;
        }
    }

    while (std::getline(file, line)) {
        lineNum++;

        // 跳过空行
        if (line.empty()) continue;

        // 打印原始行用于调试
        std::cout << "Processing line " << lineNum << ": " << line << std::endl;

        // 分割行数据 - 确保正确处理连续空格
        auto values = splitString(line, ' '); // 添加trim选项

        if (values.size() != colCount) {
            std::cerr << "Line " << lineNum << " has " << values.size()
                << " columns, expected " << colCount << ". Skipping." << std::endl;
            continue;
        }

        // 更新参数值
        for (int i = 0; i < colCount; ++i) {
            colValues[i] = values[i];
            cbCols[i] = values[i].length();

            // 调试输出
            std::cout << "Column " << i + 1 << ": " << colValues[i] << std::endl;
        }

        // 执行插入
        ret = SQLExecute(stmt);
        if (ret != SQL_SUCCESS && ret != SQL_SUCCESS_WITH_INFO) {
            SQLCHAR sqlState[1024] = { 0 };
            SQLCHAR message[1024] = { 0 };
            SQLSMALLINT length;
            SQLError(SQL_NULL_HENV, dbc, stmt, sqlState, NULL, message, sizeof(message), &length);
            std::cerr << "Error inserting line " << lineNum << ": " << message << std::endl;
            continue;
        }
        successCount++;
    }

    std::cout << "Successfully imported " << successCount << " out of " << (lineNum - 1) << " rows" << std::endl;

    // 12. 清理资源
    SQLFreeHandle(SQL_HANDLE_STMT, stmt);
    SQLDisconnect(dbc);
    SQLFreeHandle(SQL_HANDLE_DBC, dbc);
    SQLFreeHandle(SQL_HANDLE_ENV, env);

    return true;
}


void AlignmentOutput::getTrainPointsAndStakeId(vector<Vector3d>& trainCenterPts, vector<Vector3d>& stakeId)
{
    //MyCloud mycloud_c;
    //for (int i = 0; i < trainCenterPts.size(); i++)//xyz均需去中心化
    //{
    //    pcl::PointXYZRGBA p;
    //    p.x = trainCenterPts[i][0];
    //    p.y = trainCenterPts[i][1];
    //    p.z = trainCenterPts[i][2];
    //    mycloud_c.cloud->points.push_back(p);
    //}
    //MyCloudPtr cloud = std::make_shared<MyCloud>();
    //cloud->fileBaseName = mycloud_c.fileBaseName;
    //cloud->cloud = mycloud_c.cloud;
  
    //this->mycloud = cloud;
    //this->stakeID_distance_2 = stakeId;
    //
    //std::cout << stakeID_distance.size() << std::endl;
}

inline Vector3d intersectionOflines(Eigen::VectorXf l1, Eigen::VectorXf l2)//两条相交直线的交点
{
    Vector3d intersectionOflines;

    double A1 = l1[4];
    double B1 = -l1[3];
    double C1 = l1[3] * l1[1] - l1[4] * l1[0];
    double A2 = l2[4];
    double B2 = -l2[3];
    double C2 = l2[3] * l2[1] - l2[4] * l2[0];
    intersectionOflines[0] = (B1 * C2 - B2 * C1) / (A1 * B2 - A2 * B1);
    intersectionOflines[1] = (A2 * C1 - A1 * C2) / (A1 * B2 - A2 * B1);
    intersectionOflines[2] = 0;
    return intersectionOflines;
}

inline std::string escapeForDxf(const std::string& input) {
    std::string output = input;
    size_t pos = 0;
    while ((pos = output.find("\\\"", pos)) != std::string::npos) {
        output.replace(pos, 2, "\\\\\""); // 将 \" 替换为 \\"
        pos += 2;
    }
    return output;
}


// 将十进制度数转换为度分秒格式
inline QString decimalToDMS(float decimalDegrees) {
    // 提取度（整数部分）
    int degrees = static_cast<int>(decimalDegrees);

    // 计算剩余的小数部分并转换为分
    double remaining = (decimalDegrees - degrees) * 60;
    int minutes = static_cast<int>(remaining);

    // 计算剩余的小数部分并转换为秒
    double seconds = (remaining - minutes) * 60;
    char ch = '"';
    string s1;
    s1= ch;
    QString s = QString::number(degrees, 'f', 0) + "°" + QString::number(minutes, 'f', 0) + "'" + QString::number(seconds, 'f', 2) + QString::fromStdString(s1);
    //// 输出度分秒格式（如 12°20'44"）
    //std::cout << degrees << "° "
    //    << minutes << "' "
    //    << std::fixed << std::setprecision(2) << seconds << "\""
    //    << std::endl;
    return s;
}

// 将十进制度数转换为度分秒罗列格式
inline double decimalToDMS_(float decimalDegrees) {
    // 提取度（整数部分）
    int degrees = static_cast<int>(decimalDegrees);

    // 计算剩余的小数部分并转换为分
    double remaining = (decimalDegrees - degrees) * 60;
    int minutes = static_cast<int>(remaining);

    // 计算剩余的小数部分并转换为秒
    double seconds = (remaining - minutes) * 60;
    char ch = '"';
    string s1;
    s1 = ch;
    QString s = QString::number(degrees, 'f', 0) + "°" + QString::number(minutes, 'f', 0) + "'" + QString::number(seconds, 'f', 2) + QString::fromStdString(s1);
    ////若度分秒格式（如 12°20'44"）
    // 返回12.204400
    //std::cout << degrees << "° "
    //    << minutes << "' "
    //    << std::fixed << std::setprecision(2) << seconds << "\""
    //    << std::endl;
    double ang = degrees + minutes * 0.01 + seconds * 0.0001;
    ang = QString::number(ang, 'd', 6).toDouble();
    return ang;
}


void AlignmentOutput::calcuateDiff()
{
    calcuateAlignmentPoints();//dis_points存储了读入的原始数据 点号(初始里程)-X-Y,该函数计算各原始点对应的拟合点,并计算该拟合点对应的里程，将里程赋给dis_points[i][0]

    vector<Vector3d> raw_points;
    for (int i = 0; i < dis_points.size(); i++)
    {
        Vector3d raw_p;
        raw_p[0] = dis_points[i][1] - mycloud->offset.x();
        raw_p[1] = dis_points[i][2] - mycloud->offset.y();
        raw_points.push_back(raw_p);
    }

    // 使用 QTextCodec 将字符串转换为 ANSI 编码（GBK） 
    QTextCodec* codec = QTextCodec::codecForName("GBK");
    // 写入表头 
    QString headerLine = QString("%1 %2\n")
        .arg("里程", -20)
        .arg("拨距", -20);

    std::string headerGbk = codec->fromUnicode(headerLine).toStdString();

    ofstream out_txt_file_1;
    ofstream out_txt_file_2;
    out_txt_file_1.open("diff.txt", ios::out | ios::trunc);
    out_txt_file_2.open("diff_alignmets.txt", ios::out | ios::trunc);

    out_txt_file_1
        << "里程" << " "
       /* << setw(20) << "原始点X" << " "
        << setw(20) << "原始点Y" << " "
        << setw(20) << "优化点X" << " "
        << setw(20) << "优化点Y" << " "*/
        << setw(20) << "拨距" << " "
        << endl;

    out_txt_file_2 << headerGbk;

    vector<int> flag;
    Vector3d normal1, normal2;
    for (int i = 0; i < raw_points.size() - 1; i++)
    {
        normal1[0] = -(raw_points[i][0] - op_points[i][1]);
        normal1[1] = -(raw_points[i][1] - op_points[i][2]);
        normal2[0] = (raw_points[i + 1][0] - raw_points[i][0]);
        normal2[1] = (raw_points[i + 1][1] - raw_points[i][1]);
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

    normal1[0] = -(raw_points[raw_points.size() - 1][0] - op_points[raw_points.size() - 1][1]);
    normal1[1] = -(raw_points[raw_points.size() - 1][1] - op_points[raw_points.size() - 1][2]);
    normal2[0] = (raw_points[raw_points.size() - 1][0] - raw_points[raw_points.size() - 2][0]);
    normal2[1] = (raw_points[raw_points.size() - 1][1] - raw_points[raw_points.size() - 2][1]);
    double cross = normal2[0] * normal1[1] - normal2[1] * normal1[0];
    if (cross > 0)//现在是左偏为负，右偏为正
    {
        flag.push_back(1);
    }
    else
    {
        flag.push_back(-1);
    }

    double shift_sum = 0;

    for (int i = 0; i < raw_points.size(); i++)
    {
        out_txt_file_1
            << "K" << setiosflags(ios::fixed) << setprecision(0) << int(op_points[i][0] / 1000) << "+" << setiosflags(ios::fixed) << setprecision(2) << fmod(op_points[i][0], 1000) << " "
           /* << setw(20) << setiosflags(ios::fixed) << setprecision(4) << raw_points[i][0] + mycloud->offset.x() << " "
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << raw_points[i][1] + mycloud->offset.y() << " "
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << op_points[i][1] + mycloud->offset.x() << " "
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << op_points[i][2] + mycloud->offset.y() << " "*/
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << flag[i] * sqrt((raw_points[i][0] - op_points[i][1]) * (raw_points[i][0] - op_points[i][1]) + (raw_points[i][1] - op_points[i][2]) * (raw_points[i][1] - op_points[i][2])) << " "
            << endl;
        shift_sum += (raw_points[i][0] - op_points[i][1]) * (raw_points[i][0] - op_points[i][1]) + (raw_points[i][1] - op_points[i][2]) * (raw_points[i][1] - op_points[i][2]);
    }

    shift_RMSE = sqrt(shift_sum / (raw_points.size()));

    out_txt_file_1.close();

    for (int i = 0; i < raw_points.size(); i++)
    {
        out_txt_file_2 << "K" << setiosflags(ios::fixed) << setprecision(0) << stakeID_distance[i][0] << "+" << setiosflags(ios::fixed) << setprecision(2) << fmod(dis_points[i][0], 1000) << " "
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << flag[i] * sqrt((raw_points[i][0] - op_points[i][1]) * (raw_points[i][0] - op_points[i][1]) + (raw_points[i][1] - op_points[i][2]) * (raw_points[i][1] - op_points[i][2])) << " "
            << endl;
    }
    out_txt_file_2.close();

    ofstream closest;
    closest.open("closest.txt", ios::out | ios::trunc);
    for (int i = 0; i < op_points.size(); i++)
    {
        closest
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << op_points[i][1]<< " "
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << op_points[i][2]<< " "
            << endl;
    }
    closest.close();
}

void AlignmentOutput::calcuateAlignmentPoints()//计算拟合后的节点，用于与原始点计算拨距
{
    vector<Point1> alignmentsPts;
    for (int i = 0; i < vec_alignmentElements.size(); i++)
    {
        Point1 p = vec_alignmentElements[i].startPt;
        alignmentsPts.push_back(p);
    }
    int alignments_num = vec_alignmentElements.size();
    Point1 p_end = vec_alignmentElements[alignments_num-1].endPt;
    alignmentsPts.push_back(p_end);

    ofstream out_txt_file_1;
    ofstream out_txt_file_2;
    out_txt_file_1.open("alignmentsPts.txt", ios::out | ios::trunc);
    out_txt_file_2.open("dis_points.txt", ios::out | ios::trunc);
    for (int i = 0; i < alignmentsPts.size(); i++)
    {
        out_txt_file_1
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << alignmentsPts[i].x << " "
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << alignmentsPts[i].y << " "
            << endl;
    }
    out_txt_file_1.close();
    for (int i = 0; i < dis_points.size(); i++)
    {
        out_txt_file_2
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << dis_points[i][1] - mycloud->offset.x() << " "
            << setw(20) << setiosflags(ios::fixed) << setprecision(4) << dis_points[i][2] - mycloud->offset.y() << " "
            << endl;
    }
    out_txt_file_2.close();

    for (int i = 0; i < dis_points.size(); i++)
    {
        //首先确定该点属于哪个线形
        int alignments_flag = 0;

        Point1 P(dis_points[i][1] - mycloud->offset.x(), dis_points[i][2] - mycloud->offset.y());
        //粗略搜索最近点
        int min_index = 0;
        double min_dist = std::numeric_limits<double>::max();
        for (int j = 0; j < alignmentsPts.size(); ++j)
        {
            double dist = distance(alignmentsPts[j], P);
            if (dist < min_dist) 
            {
                min_dist = dist;
                min_index = j;
            }
        }

        if (min_index > 0 && (min_index + 1) < alignmentsPts.size())
        {
            Point1 n_Pmin_index_P;
            n_Pmin_index_P.x = P.x - alignmentsPts[min_index].x;
            n_Pmin_index_P.y = P.y - alignmentsPts[min_index].y;
            Point1 n_Pmin_index_before_P;
            n_Pmin_index_before_P.x = alignmentsPts[min_index - 1].x - alignmentsPts[min_index].x;
            n_Pmin_index_before_P.y = alignmentsPts[min_index - 1].y - alignmentsPts[min_index].y;
            if ((n_Pmin_index_P.x * n_Pmin_index_before_P.x + n_Pmin_index_P.y * n_Pmin_index_before_P.y) > 0)
            {
                min_index = min_index-1;
            }
            else
            {
                min_index = min_index;
            }
        }

        if (min_index + 1 == alignmentsPts.size())
            min_index = min_index - 1;

        alignments_flag = min_index;
        //cout << "alignments_flag:" << alignments_flag << endl;

        if (vec_alignmentElements[alignments_flag].name == "line")
        {
            getLineAlignmentPt(dis_points[i], alignments_flag);//获取直线线形上的拟合点,传入参数为原始点坐标和该原始点对应的线形段序号
        }
        if (vec_alignmentElements[alignments_flag].name == "arc")
        {
            getArcAlignmentPt(dis_points[i], alignments_flag);//获取圆弧线形上的拟合点,传入参数为原始点坐标和该原始点对应的线形段序号
        }
        if (vec_alignmentElements[alignments_flag].name == "spiral")
        {
            getSpiralAlignmentPt(dis_points[i], alignments_flag);//获取缓和曲线线形上的拟合点,传入参数为原始点坐标和该原始点对应的线形段序号
        }
    }
}

// 计算向量点积
double inline dotProduct(const Point1& a, const Point1& b) {
    return a.x * b.x + a.y * b.y;
}

void AlignmentOutput::getLineAlignmentPt(Vector3d dis_point, int alignments_flag)//获取直线线形上的拟合点,传入参数为原始点坐标和该原始点对应的线形段序号
{
    Point1 AB = { vec_alignmentElements[alignments_flag].endPt.x - vec_alignmentElements[alignments_flag].startPt.x, 
        vec_alignmentElements[alignments_flag].endPt.y - vec_alignmentElements[alignments_flag].startPt.y };      // 向量AB
    Point1 AP = { dis_point[1] - vec_alignmentElements[alignments_flag].startPt.x - mycloud->offset.x(),
        dis_point[2] - vec_alignmentElements[alignments_flag].startPt.y - mycloud->offset.y() };      // 向量AP

    // 计算投影参数t = (AP·AB) / (AB·AB)
    double t = dotProduct(AP, AB) / dotProduct(AB, AB);

    Vector3d op_p;
    // 判断投影点位置
    if (t <= 0.0)
    {
        op_p[1] = vec_alignmentElements[alignments_flag].startPt.x;
        op_p[2] = vec_alignmentElements[alignments_flag].startPt.y;
    }// 最近点为A
    else
    {
        if (t >= 1.0)
        {
            op_p[1] = vec_alignmentElements[alignments_flag].endPt.x;
            op_p[2] = vec_alignmentElements[alignments_flag].endPt.y;
        }// 最近点为B
        else
        {
            op_p[1] = vec_alignmentElements[alignments_flag].startPt.x + t * AB.x;
            op_p[2] = vec_alignmentElements[alignments_flag].startPt.y + t * AB.y;
            // 返回投影点Q = A + t*AB
        }
    }

    double alignments_length = dis_points[0][0];
    for (int i = 0; i < alignments_flag; i++)
    {
        alignments_length += vec_alignmentElements[i].length;
    }

    Point1 startPt(vec_alignmentElements[alignments_flag].startPt.x,
        vec_alignmentElements[alignments_flag].startPt.y);
    Point1 endPt(op_p[1], op_p[2]);
    alignments_length += distance(startPt,endPt);

    op_p[0] = alignments_length;
    op_points.push_back(op_p); //op_p存储优化点 里程-X-Y
}

// 标准化角度到[0,2π)范围
static double inline normalizeAngle(double angle) {
    while (angle < 0) angle += 2 * M_PI;
    while (angle >= 2 * M_PI) angle -= 2 * M_PI;
    return angle;
}

// 获取圆弧上某点的坐标
Point1 pointAt(Point1 center, double radius, double angle)
{
    return center + Point1(radius * cos(angle), radius * sin(angle));
}

// 检查角度是否在圆弧范围内
bool inline containsAngle(double start_angle,double end_angle,double angle,double ccw)
{
    angle = normalizeAngle(angle);
    double sa = normalizeAngle(start_angle);
    double ea = normalizeAngle(end_angle);

    if (ccw) {
        if (sa <= ea) return angle >= sa && angle <= ea;
        else return angle >= sa || angle <= ea;
    }
    else {
        if (sa >= ea) return angle <= sa && angle >= ea;
        else return angle <= sa || angle >= ea;
    }
}

// 计算向量夹角（弧度，范围[0,π]）
double inline angleBetweenVectors(const Point1& a, const Point1& b) {
    double dot = a.x * b.x + a.y * b.y;
    double det = a.x * b.y - a.y * b.x;
    return std::atan2(det, dot); // 使用atan2保留方向信息
}

// 计算圆弧长度
double inline calculateArcLength(const Point1& center,
    const Point1& start,
    const Point1& end,
    bool isCounterClockwise = true) {
    // 1. 验证半径一致性
    double radius1 = distance(center, start);
    double radius2 = distance(center, end);
    const double epsilon = 1e-6;

    if (std::abs(radius1 - radius2) > epsilon) {
        std::cerr << "错误：起点和终点到圆心的距离不相等" << std::endl;
        return 0.0;
    }
    double radius = radius1;

    // 2. 计算起始和终止向量
    Point1 vec_start = start - center;
    Point1 vec_end = end - center;

    // 3. 计算夹角
    double angle = angleBetweenVectors(vec_start, vec_end);

    // 4. 调整角度方向
    if (angle < 0 && isCounterClockwise) {
        angle += 2 * M_PI;
    }
    else if (angle > 0 && !isCounterClockwise) {
        angle -= 2 * M_PI;
    }

    // 5. 计算弧长
    return std::abs(angle) * radius;
}

void AlignmentOutput::getArcAlignmentPt(Vector3d dis_point, int alignments_flag)//获取圆弧线形上的拟合点,传入参数为原始点坐标和该原始点对应的线形段序号
{
    Vector3d op_p;
    // 1. 计算点到圆心的向量
    Point1 startPt=vec_alignmentElements[alignments_flag].startPt;
    Point1 endPt=vec_alignmentElements[alignments_flag].endPt;

    Point1 vec,vec_start,vec_end,p,center;
    center = vec_alignmentElements[alignments_flag].center;
    p.x = dis_point[1] - mycloud->offset.x();
    p.y = dis_point[2] - mycloud->offset.y();
    vec = p - center;
    vec_start = startPt - center;
    vec_end = endPt - center;
    // 2. 计算该向量及起点向量和终点向量的角度
    double angle = atan2(vec.y, vec.x);
    double start_angle = atan2(vec_start.y, vec_start.x);
    double end_angle = atan2(vec_end.y, vec_end.x);

    double radius= vec_alignmentElements[alignments_flag].R;
    bool ccw= vec_alignmentElements[alignments_flag].isCCW;

    // 3. 检查该角度是否在圆弧范围内
    if (containsAngle(start_angle,end_angle,angle,ccw)) 
    {
        // 如果在范围内，最近点就是该方向的圆弧点
        Point1 p=pointAt(center, radius, angle);
        op_p[1] = p.x;
        op_p[2] = p.y;
    }
    else 
    {
        // 如果不在范围内，最近点只能是起点或终点
        Point1 start_point = pointAt(center, radius, start_angle);
        Point1 end_point = pointAt(center, radius, end_angle);

        double dist_start = distance(p, start_point);
        double dist_end = distance(p, end_point);

        if (dist_start < dist_end)
        {
            op_p[1] = start_point.x;
            op_p[2] = start_point.y;
        }
        else
        {
            op_p[1] = end_point.x;
            op_p[2] = end_point.y;
        } 
    }

    double alignments_length = dis_points[0][0];
    for (int i = 0; i < alignments_flag; i++)
    {
        alignments_length += vec_alignmentElements[i].length;
    }

    Point1 targetPt(op_p[1], op_p[2]);
    double dis = calculateArcLength(center,startPt,targetPt,ccw);
    alignments_length += dis;
    op_p[0] = alignments_length;
    op_points.push_back(op_p); //op_p存储优化点 里程-X-Y
}


// 回旋曲线（Clothoid）计算类
class Clothoid {
private:
    double A;          // 回旋参数
    Point1 startPoint;  // 起点坐标
    double startAngle; // 起始角度（弧度）
    bool isClockwise;  // 是否为顺时针方向
    bool ex;//是否是入曲线
    double L;//缓和曲线长
    // 菲涅尔积分近似计算（7阶泰勒展开）
    Point1 fresnel(double s) const {
        const double s2 = s * s, s3 = s2 * s, s5 = s3 * s2, s7 = s5 * s2;
        const double A2 = A * A, A4 = A2 * A2, A6 = A4 * A2;
        const double sign = isClockwise ? -1.0 : 1.0;
        //cout << sign << endl;
        return Point1(
            s - s5 / (40 * A4) + s7 / (3456 * A6),  // x(s)
            sign * (s3 / (6 * A2) - s7 / (336 * A6)) // y(s)
        );
    }

    // 导数计算（切线方向）
    Point1 derivative(double s) const {
        const double s2 = s * s, s4 = s2 * s2, s6 = s4 * s2;
        const double A2 = A * A, A4 = A2 * A2, A6 = A4 * A2;
        const double sign = isClockwise ? -1.0 : 1.0;
        //cout << sign << endl;
        return Point1(
            1 - s4 / (8 * A4) + s6 / (576 * A6),    // dx/ds
            sign * (s2 / (2 * A2) - s6 / (56 * A6)) // dy/ds
        );
    }

public:
    Clothoid(double A_, Point1 start_, double angle_, double L_,bool ex_,bool clockwise_)
        : A(A_), startPoint(start_), startAngle(angle_),L(L_), ex(ex_),isClockwise(clockwise_) {}

    // 获取曲线上点（全局坐标）
    Point1 pointAt(double s) const {
        Point1 local = fresnel(s);
        double cosa = cos(startAngle);
        double sina = sin(startAngle);
        return Point1(
            startPoint.x + local.x * cosa - local.y * sina,
            startPoint.y + local.x * sina + local.y * cosa
        );
    }

    // 计算曲线长度（从起点到参数s处的弧长）
    double arcLength(double s) const {
        // 使用数值积分（辛普森法）
        auto integrand = [this](double t) {
            Point1 deriv = derivative(t);
            return std::sqrt(deriv.x * deriv.x + deriv.y * deriv.y);
        };

        const int n = 20; // 积分分段数
        const double h = s / n;
        double sum = integrand(0) + integrand(s);

        for (int i = 1; i < n; i += 2) {
            sum += 4 * integrand(i * h);
        }
        for (int i = 2; i < n - 1; i += 2) {
            sum += 2 * integrand(i * h);
        }

        return h * sum / 3;
    }

    // 通过坐标反求曲线长度（二分法）
    double findLengthToPoint(const Point1& target, double maxS, double tol = 1e-4) const {
        auto distanceSq = [this, &target](double s) {
            Point1 p = pointAt(s);
            double dx = p.x - target.x;
            double dy = p.y - target.y;
            return dx * dx + dy * dy;
        };

        // 先离散化粗略搜索
        const int n = 100;
        double minS = 0;
        double minDist = std::numeric_limits<double>::max();

        for (int i = 0; i <= n; ++i) {
            double s = maxS * i / n;
            double dist = distanceSq(s);
            if (dist < minDist) {
                minDist = dist;
                minS = s;
            }
        }

        // 二分法精确化
        double left = std::max(0.0, minS - maxS / n);
        double right = std::min(maxS, minS + maxS / n);

        while (right - left > tol) {
            double mid = (left + right) / 2;
            Point1 p = pointAt(mid);
            Point1 tangent = derivative(mid);
            Point1 vec = target - p;

            if (ex)
            {
                tangent.x = -tangent.x;
                tangent.y = -tangent.y;
            }

            if (vec.x * tangent.x + vec.y * tangent.y > 0) {
                left = mid;
            }
            else {
                right = mid;
            }
        }

        return arcLength((left + right) / 2);
    }

    // 查找回旋曲线上距离给定点最近的点
    Point1 findClosestPointOnSpiral(const Point1& P, double A, double L, double tol = 1e-5) {
        // 1. 离散化缓和曲线
        const int num_samples = 100;
        std::vector<Point1> points;
        std::vector<double> s_values;

        for (int i = 0; i <= num_samples; ++i) {
            double s = L * i / num_samples;
            s_values.push_back(s);
            points.push_back(pointAt(s));
        }

        ofstream out_txt_file_1;
        out_txt_file_1.open("findClosestPointOnSpiral.txt", ios::out | ios::trunc);
        for (int i = 0; i < points.size(); i++)
        {
            out_txt_file_1
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << points[i].x << " "
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << points[i].y << " "
                << endl;
        }
        out_txt_file_1.close();

        // 2. 粗略搜索最近点
        int min_index = 0;
        double min_dist = std::numeric_limits<double>::max();

        for (int i = 0; i < points.size(); ++i) 
        {
            double dist = distance(points[i], P);
            if (dist < min_dist) 
            {
                min_dist = dist;
                min_index = i;
            }
        }

        //std::cout << min_index << endl;

        // 确定二分搜索范围
        double s_left = (min_index > 0) ? s_values[min_index - 1] : 0.0;
        double s_right = (min_index < num_samples) ? s_values[min_index + 1] : L;

        // 3. 二分法精确优化
        while (s_right - s_left > tol) 
        {
            double s_mid = (s_left + s_right) / 2.0;
            Point1 r_mid = pointAt(s_mid);
            Point1 tangent = derivative(s_mid);

            // 计算 (r(s)-P)·r'(s)
            double f = (r_mid.x - P.x) * (tangent.x) + (r_mid.y - P.y) * (tangent.y);
            if (ex)
                f = -f;

            if (f > 0.0) 
            {
                s_right = s_mid;
            }
            else 
            {
                s_left = s_mid;
            }
        }

        // 返回最终结果
        return pointAt((s_left + s_right) / 2.0);
    }
};

void AlignmentOutput::getSpiralAlignmentPt(Vector3d dis_point, int alignments_flag)//获取缓和曲线线形上的拟合点,传入参数为原始点坐标和该原始点对应的线形段序号
{
    Vector3d op_p;
    Point1 target(dis_point[1] - mycloud->offset.x(), dis_point[2] - mycloud->offset.y());  // 目标点
    double A = vec_alignmentElements[alignments_flag].A;          // 回旋参数
    double L = vec_alignmentElements[alignments_flag].length;           // 曲线长度

    double alignments_length = dis_points[0][0];
    for (int i = 0; i < alignments_flag; i++)
    {
        alignments_length += vec_alignmentElements[i].length;
    }

    if (vec_alignmentElements[alignments_flag + 1].name == "arc")
    {
        Point1 startPt = vec_alignmentElements[alignments_flag].startPt;   //曲线起点
        Point1 line_direction = vec_alignmentElements[alignments_flag - 1].endPt -
            vec_alignmentElements[alignments_flag - 1].startPt;

        double startAngle = atan2(line_direction.y, line_direction.x);  //曲线起始角度
        bool isCCW = !vec_alignmentElements[alignments_flag+1].isCCW;
        Clothoid curve(A, startPt, startAngle, L, true, isCCW);

        Point1 closest = curve.findClosestPointOnSpiral(target, A, L);
        op_p[1] = closest.x;
        op_p[2] = closest.y;

        double dis = curve.findLengthToPoint(closest, L);// 计算从起点到该点的曲线长度
        alignments_length += dis;
        op_p[0] = alignments_length;
        op_points.push_back(op_p); //op_p存储优化点 里程-X-Y
    }

    if (vec_alignmentElements[alignments_flag + 1].name == "line")
    {
        Point1 startPt = vec_alignmentElements[alignments_flag].endPt;   //曲线起点

        Point1 line_direction = vec_alignmentElements[alignments_flag + 1].startPt -
            vec_alignmentElements[alignments_flag + 1].endPt;

        double startAngle = atan2(line_direction.y,line_direction.x);  //曲线起始角度
        bool isCCW = vec_alignmentElements[alignments_flag-1].isCCW;
        Clothoid curve(A, startPt, startAngle,L,false, isCCW);

        Point1 closest = curve.findClosestPointOnSpiral(target, A, L);
        op_p[1] = closest.x;
        op_p[2] = closest.y;

        double dis = L-curve.findLengthToPoint(closest, L);// 计算从起点到该点的曲线长度
        alignments_length += dis;
        op_p[0] = alignments_length;
        op_points.push_back(op_p); //op_p存储优化点 里程-X-Y
    }
}

// 模拟退火算法
std::vector<double> AlignmentOutput::simulated_annealing(const std::vector<double>& initial_params,
    std::function<std::vector<double>(const std::vector<double>&)> proposal_distribution,
    std::function<double(const std::vector<double>&)> target_distribution,
    double initial_temperature = 1, double cooling_rate = 0.95, int num_iterations = 20000) {
    std::vector<double> current_params = initial_params;
    double current_energy = target_distribution(current_params);
    double temperature = initial_temperature;
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> dis(0.0, 1.0);


    QString current_params_path = "current_params.txt";//设置文件路径、名、格式
    ofstream out_current_params;
    out_current_params.open(current_params_path.toStdString());

    QString candidate_params_path = "candidate_params.txt";//设置文件路径、名、格式
    ofstream out_candidate_params;
    out_candidate_params.open(candidate_params_path.toStdString());

    QString current_energy_path = "current_energy.txt";//设置文件路径、名、格式
    ofstream out_current_energy;
    out_current_energy.open(current_energy_path.toStdString());


    for (int i = 0; i < num_iterations; ++i) {
        std::vector<double> candidate_params = proposal_distribution(current_params);
        double candidate_energy = target_distribution(candidate_params);



        for (int i = 0; i < current_params.size(); i = i + 2)
        {
            out_current_params
                << setiosflags(ios::fixed) << setprecision(6) << current_params[i] << " "
                << setiosflags(ios::fixed) << setprecision(6) << current_params[i + 1] << " "
                << endl;
        }
        /*out_current_params.close();*/



        for (int i = 0; i < candidate_params.size(); i = i + 2)
        {
            out_candidate_params
                << setiosflags(ios::fixed) << setprecision(6) << candidate_params[i] << " "
                << setiosflags(ios::fixed) << setprecision(6) << candidate_params[i + 1] << " "
                << endl;
        }
        /*out_candidate_params.close();*/



        out_current_energy
            << setiosflags(ios::fixed) << setprecision(6) << current_energy << " "
            << setiosflags(ios::fixed) << setprecision(6) << candidate_energy << " "
            << setiosflags(ios::fixed) << setprecision(6) << exp((current_energy - candidate_energy) / temperature) << " "
            << setiosflags(ios::fixed) << setprecision(6) << dis(gen) << " "
            << endl;
        /*out_current_energy.close();*/


        if (candidate_energy < current_energy || std::exp((current_energy - candidate_energy) / temperature) > dis(gen)) {
            current_params = candidate_params;
            current_energy = candidate_energy;
        }
        temperature *= cooling_rate;
    }
    return current_params;
}

void AlignmentOutput::alignmentParaOptimization()//线形参数优化
{
    //lines_coefficients 前后切线参数 k b
    //R = arc_alignments;圆弧半径     R
    //double lo1 = alignments_name_length_vec[1].length; 缓和曲线长 lo1 lo2

    // 定义目标分布函数
    auto target_distribution = [this](const std::vector<double>& params) {

        //一个线形单元的参数
        lines_coefficients[0][0] = params[0];//第一条直线的参数
        lines_coefficients[0][1] = params[1];//第一条直线的参数
        lines_coefficients[1][0] = params[2];//第二条直线的参数
        lines_coefficients[1][1] = params[3];//第二条直线的参数
        alignments_name_length_vec[1].length= params[4];//第一条缓和曲线长
        alignments_name_length_vec[3].length = params[5];//第二条缓和曲线长
        arc_alignments[0] = params[6];//圆弧半径
       

        selectedPolygon.clear();
        vec_alignmentElements.clear();

        lines_intersections_vertical_stakeID.clear();//存储标注里程处的里程text,用于界面显示
        lines_intersections_vertical_stakeID_op.clear();//存储标注里程处的里程text,用于dxf保存
        lines_100m_vertical_stakeID_op.clear();//存储标注里程处的里程text,用于dxf保存

        lines_intersections.clear();//保存交线端点，用于绘制dxf
        lines_intersections_op.clear();//保存交线端点，用于绘制dxf

        lines_intersections_vertical.clear();//保存直线端点垂直标线端点，用于绘制dxf
        lines_intersections_vertical_op.clear();//保存直线端点垂直标线端点，用于绘制dxf
        lines_100m_vertical_op.clear();//保存直线端点垂直标线端点，用于绘制dxf

        tedaqiaochaqi_points.clear();//保存特大桥插旗点
        chaqiPara_vec.clear();//插旗参数

        label_vec.clear();//存储添加属性的label
        label_vec_lines_vertical.clear();//存储ZH HY YH HZ里程标签label
        label_vec_100m.clear();//存储百米桩里程标签label
        label_vec_JD.clear();//存储直线段交点标签label
        label_vec_biazhu.clear();//存储直线段交点标注标签label
        pointsID_biaozhu.clear();//点号标注
        op_points.clear();//优化后的点要更新


        alignmentParaShow();
        calcuateDiff();


        double en = shift_RMSE;
        cout << "en:" << en << endl;
        return en;
    };

    // 定义提议分布函数
    auto proposal_distribution = [](const std::vector<double>& current_params) {
        std::vector<double> new_params = current_params;
        std::random_device rd;
        std::mt19937 gen(rd());
        std::normal_distribution<> dis(0, 0.0005);
       
        for (size_t i = 0; i < 4; i++) {
            new_params[i] += dis(gen);
        }
        for (size_t i = 4; i < new_params.size(); i++) {
            new_params[i] += dis(gen)*1000;
        }
        return new_params;
    };


    // 初始参数，包含 h 和 l
    std::vector<double> initial_params = {
        lines_coefficients[0][0],//第一条直线的参数
        lines_coefficients[0][1],//第一条直线的参数
        lines_coefficients[1][0],//第二条直线的参数
        lines_coefficients[1][1],//第二条直线的参数
        alignments_name_length_vec[1].length,//第一条缓和曲线长
        alignments_name_length_vec[3].length,//第二条缓和曲线长
        arc_alignments[0] //圆弧半径
    };
    // 运行模拟退火算法
    std::vector<double> result_params = simulated_annealing(initial_params, proposal_distribution, target_distribution);

    lines_coefficients[0][0] = result_params[0];//第一条直线的参数
    lines_coefficients[0][1] = result_params[1];//第一条直线的参数
    lines_coefficients[1][0] = result_params[2];//第二条直线的参数
    lines_coefficients[1][1] = result_params[3];//第二条直线的参数
    alignments_name_length_vec[1].length = result_params[4];//第一条缓和曲线长
    alignments_name_length_vec[3].length = result_params[5];//第二条缓和曲线长
    arc_alignments[0] = result_params[6];//圆弧半径

    optimization_flag = 1;//标记优化已经完成
}

void AlignmentOutput::alignmentParaShow()
{
    renderWidget_->removeAllShapes();
    renderWidget_->removeAllPointClouds();

    for (int i = 0; i < pointsID_biaozhu.size(); i++)
    {
        pointsID_biaozhu[i].label->hide();
    }
    for (int i = 0; i < label_vec_lines_vertical.size(); i++)
    {
        label_vec_lines_vertical[i].label->hide();
    }
    for (int i = 0; i < label_vec.size(); i++)
    {
        label_vec[i].label->hide();
    }
    for (int i = 0; i < label_vec_100m.size(); i++)
    {
        label_vec_100m[i].label->hide();
    }
    for (int i = 0; i < label_vec_JD.size(); i++)
    {
        label_vec_JD[i].label->hide();
    }
    for (int i = 0; i < label_vec_biazhu.size(); i++)
    {
        for (int j = 0; j < label_vec_biazhu[i].size(); j++)
        {
            label_vec_biazhu[i][j].label->hide();
        }
    }

    renderWidget_->removeAllShapes();
    pcl::PointXYZ startPt, endPt;
    vector<Vector3d>lines_intersection;
    vector<Vector3d>lines_intersection_vertical;

    pointsID_biaozhu.clear();
    label_vec_lines_vertical.clear();
    label_vec_JD.clear();
    label_vec_biazhu.clear();
    lines_intersections.clear();

    // 使用 QTextCodec 将字符串转换为 ANSI 编码（GBK） 
    QTextCodec* codec = QTextCodec::codecForName("GBK");
    // 写入表头 
    QString headerLine = QString("%1 %2 %3 %4 %5 %6 %7 %8 %9 %10 %11 %12 %13 %14 %15 %16 %17\n")
        .arg("交点号", -20)
        .arg("坐标N", -20) 
        .arg("坐标E", -20) 
        .arg("偏角", -20) 
        .arg("曲线半径", -20)
        .arg("前缓和曲线", -20)
        .arg("后缓和曲线", -20)
        .arg("前切线长", -20)
        .arg("后切线长", -20)
        .arg("曲线长", -20)
        .arg("夹直线长", -20)
        .arg("起点里程冠号", -20)
        .arg("起点里程", -20)
        .arg("终点里程冠号", -20)
        .arg("终点里程", -20)
        .arg("内业断链", -20)
        .arg("附注", -20);
    
    std::string headerGbk = codec->fromUnicode(headerLine).toStdString(); 
    ofstream out_txt_file_alignmets;
    out_txt_file_alignmets.open("out_txt_file_alignmets.txt", ios::out | ios::trunc);
    out_txt_file_alignmets << headerGbk ;
    ofstream out_txt_file_alignmets_utf8;
    out_txt_file_alignmets_utf8.open("out_txt_file_alignmets_utf8.txt", ios::out | ios::trunc);
    out_txt_file_alignmets_utf8
        << "交点号"//交点号
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << "坐标N" << " "//交点x
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << "坐标E" << " "//交点y
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << "偏角" << " "//偏角 左偏为负 右偏为正
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << "曲线半径" << " "//曲线半径
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << "前缓和曲线" << " "//前缓和曲线
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << "后缓和曲线" << " "//后缓和曲线
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << "前切线长" << " "//前切线长
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << "后切线长" << " "//后切线长
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << "曲线长" << " "//曲线长
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << "夹直线长" << " "//夹直线长
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << "起点里程冠号" << " "//起点里程冠号
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << "起点里程" << " "//起点里程
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << "终点里程冠号" << " "//终点里程冠号
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << "终点里程" << " "//终点里程
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << "内业断链" << " "//内业断链
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << "附注" << " "//附注
        << endl;

    Vector3d intersection;
    intersection = intersectionOflines(lines_coefficients[0], lines_coefficients[1]);
    Point1 P1(lines_points[0][0][0], lines_points[0][0][1]);      // 第一直线起点
    Point1 PI1(intersection[0], intersection[1]);    // 交点（IP）
    Point1 P2(lines_points[1][1][0], lines_points[1][1][1]);  // 第二直线终点
    Point1 entryDir = { (PI1.x - P1.x) / distance(P1,PI1), (PI1.y - P1.y) / distance(P1,PI1) };//前切线方向单位向量
    Point1 entryDir_chuzhi;
    entryDir_chuzhi.x = -entryDir.y;
    entryDir_chuzhi.y = entryDir.x;

    Point1 exitDir = { (P2.x - PI1.x) / distance(PI1,P2), (P2.y - PI1.y) / distance(PI1,P2) };//后切线方向单位向量
    Point1 exitDir_chuzhi;
    exitDir_chuzhi.x = -exitDir.y;
    exitDir_chuzhi.y = exitDir.x;

    double delta = acos(entryDir.x * exitDir.x + entryDir.y * exitDir.y);
    if (entryDir.x * exitDir.y - entryDir.y * exitDir.x < 0) delta = -delta;

    double R = arc_alignments[0];
    double lo1 = alignments_name_length_vec[1].length;
    double p1 = pow(lo1, 2) / (24 * R);  // 内移量(m)
    double q1 = lo1 / 2 - pow(lo1, 3) / (240 * pow(R, 2));  // 切线修正量(m)
    double T1 = (R + p1) * tan(abs(delta) / 2/* + beta0*/) + q1;

    double jiazhixian_first = distance(P1, PI1) - T1;

    QString ck = QString("%1")
        .arg("CK", -20);
    std::string CKGbk = codec->fromUnicode(ck).toStdString();

    out_txt_file_alignmets
        << 1//交点号
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << lines_points[0][0][0]+mycloud->offset.x() << " "//交点x
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << lines_points[0][0][1]+mycloud->offset.y() << " "//交点y
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//偏角 左偏为负 右偏为正
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//曲线半径
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//前缓和曲线
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//后缓和曲线
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//前切线长
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//后切线长
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//曲线长
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << jiazhixian_first << " "//夹直线长
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << CKGbk << " "//起点里程冠号
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << stakeID_distance[0][0] * 1000 + stakeID_distance[0][1] << " "//起点里程
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << CKGbk << " "//终点里程冠号
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << stakeID_distance[0][0] * 1000 + stakeID_distance[0][1] << " "//终点里程
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//内业断链
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//附注
        << endl;

    out_txt_file_alignmets_utf8
        << 1//交点号
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << lines_points[0][0][0] + mycloud->offset.x() << " "//交点x
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << lines_points[0][0][1] + mycloud->offset.y() << " "//交点y
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//偏角 左偏为负 右偏为正
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//曲线半径
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//前缓和曲线
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//后缓和曲线
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//前切线长
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//后切线长
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//曲线长
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << jiazhixian_first << " "//夹直线长
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << "CK" << " "//起点里程冠号
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << stakeID_distance[0][0] * 1000 + stakeID_distance[0][1] << " "//起点里程
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << "CK" << " "//终点里程冠号
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << stakeID_distance[0][0] * 1000 + stakeID_distance[0][1] << " "//终点里程
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//内业断链
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//附注
        << endl;

    vector<double> jiazhixian_vec;
    jiazhixian_vec.push_back(jiazhixian_first);//夹直线数组

    double roads_length = stakeID_distance[0][0] * 1000 + stakeID_distance[0][1];//用于存储各曲线与直线之间的端点里程
    double roads_distance = stakeID_distance[0][0] * 1000 + stakeID_distance[0][1];//用于存储各线形之间的端点里程
    double m_100_dis= stakeID_distance[0][0] * 1000 + stakeID_distance[0][1];
    //double roads_length = 71600;//用于存储各曲线与直线之间的端点里程
    //double roads_distance = 71600;//用于存储各线形之间的端点里程
    //double m_100_dis= 71600;

    Vector3d ST;
    Vector3d ST_e;
    ST[0] = lines_points[0][0][0];
    ST[1] = lines_points[0][0][1];
    vector<Vector3d> ST_;
    ST_.push_back(ST);

    if ((entryDir.x * entryDir_chuzhi.y - entryDir_chuzhi.x * entryDir.y) > 0)//标注向线路右边延申
    {
        entryDir_chuzhi.y = -entryDir_chuzhi.y;
        entryDir_chuzhi.x = -entryDir_chuzhi.x;
    }

    ST_e[0] = ST[0] - entryDir_chuzhi.x * 62;
    ST_e[1] = ST[1] - entryDir_chuzhi.y * 62;
    ST_.push_back(ST_e);
    lines_100m_vertical_op.push_back(ST_);
    lines_100m_vertical_stakeID_op.push_back("QD K"+to_string(int(roads_length/1000))+"+"+ QString::number(fmod(roads_length, 1000), 'f', 4).toStdString());

    int s_100_n = int(fmod(m_100_dis, 1000)/100);
    double yv_s = 100 - fmod(m_100_dis, 100);//开始第一个百米标
    double dis = yv_s;
    double hz_x = 0, hz_y = 0;
    for (int i = 0; i + 1 < lines_points.size(); i++)
    {
        Vector3d intersection;
        intersection = intersectionOflines(lines_coefficients[i], lines_coefficients[i + 1]);
       
        startPt.x = lines_points[i][1][0];
        startPt.y = lines_points[i][1][1];
        startPt.z = 0;
        lines_intersection.clear();
        lines_intersection.push_back(lines_points[i][1]);
        endPt.x = intersection[0];
        endPt.y = intersection[1];
        endPt.z = 0;
        lines_intersection.push_back(intersection);
        lines_intersections.push_back(lines_intersection);

        //交点标签
        label_points la_po;
        la_po.point_3D.x() = intersection[0];
        la_po.point_3D.y() = intersection[1];
        la_po.point_3D.z() = intersection[2];
        la_po.label_text = QString::fromStdString("JD" + to_string(int(i + 1)));
        Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(la_po.point_3D);
        QLabel* label = new QLabel(this->renderWidget_);
        label->setAttribute(Qt::WA_TranslucentBackground, true);
        label->setText(la_po.label_text);
        label->setGeometry(label_Pos.x() - 1, label_Pos.y() + 1, 150, 30);

        QFont font("Arial", 10);
        label->setFont(font);
        la_po.label = label;
        
    

        vector< QString> label_texts;
        label_texts.push_back(QString::fromStdString("JD" + to_string(int(i + 1))));

        Vector3f normal_line1;
        normal_line1[0] = float(intersection[0] - lines_points[i][0][0]);
        normal_line1[1] = float(intersection[1] - lines_points[i][0][1]);
        normal_line1[2] = 0;

        //cout << "lines_points[i][1][0]:" << lines_points[i][1][0] << "   " << "lines_points[i][1][1]:" << lines_points[i][1][1] << endl;

        Vector3f normal_line2;
        normal_line2[0] = float(lines_points[i + 1][1][0] - intersection[0]);
        normal_line2[1] = float(lines_points[i + 1][1][1] - intersection[1]);
        normal_line2[2] = 0;

        //cout << "lines_points[i + 1][0][0]:" << lines_points[i + 1][0][0] << "   " << "lines_points[i + 1][0][1]:" << lines_points[i + 1][0][1] << endl;

        if (normal_line1.dot(normal_line2) < 0)
            normal_line2 = -normal_line2;

        float ang = pcl::getAngle3D(normal_line1, normal_line2, true);

        if (((normal_line1[0] * normal_line2[1]) - (normal_line1[1] * normal_line2[0])) > 0)
            label_texts.push_back(QString::fromStdString("αz") + decimalToDMS(ang));

        if (((normal_line1[0] * normal_line2[1]) - (normal_line1[1] * normal_line2[0])) < 0)
            label_texts.push_back(QString::fromStdString("αy") + decimalToDMS(ang));
        double R = arc_alignments[i];
        label_texts.push_back(QString::fromStdString("R-") + QString::number(R, 'f', 0));

        double lo1 = alignments_name_length_vec[i * 4 + 1].length;
        double lo2 = alignments_name_length_vec[i * 4 + 3].length;
        double lo = (lo1 + lo2) / 2;

        label_texts.push_back(QString::fromStdString("lo-") + QString::number(lo, 'f', 0));
        
        double t1 = sqrt((lines_points[i][1][0] - intersection[0]) * (lines_points[i][1][0] - intersection[0]) + (lines_points[i][1][1] - intersection[1]) * (lines_points[i][1][1] - intersection[1]));
        double t2 = sqrt((lines_points[i + 1][0][0] - intersection[0]) * (lines_points[i + 1][0][0] - intersection[0]) + (lines_points[i + 1][0][1] - intersection[1]) * (lines_points[i + 1][0][1] - intersection[1]));
        double T = (t1 + t2) / 2;//前后切线长
        label_texts.push_back(QString::fromStdString("T-") + QString::number(T, 'f', 4));

        double L = alignments_name_length_vec[i * 4 + 1].length + alignments_name_length_vec[i * 4 + 2].length
            + alignments_name_length_vec[i * 4 + 3].length;//曲线长 即前缓和曲线+圆曲线+后缓和曲线
        label_texts.push_back(QString::fromStdString("L-") + QString::number(L, 'f', 4));

        if (((normal_line1[0] * normal_line2[1]) - (normal_line1[1] * normal_line2[0])) > 0)//左偏为负，右偏为正
            ang = -ang;
        /***********************************************************计算前后切线长和圆弧长****************************************************************/
          // 计算几何参数
       
        Point1 P1(lines_points[i][0][0], lines_points[i][0][1]);      // 第一直线起点
        Point1 PI1(intersection[0], intersection[1]);    // 交点（IP）
        Point1 P2(lines_points[i+1][1][0], lines_points[i+1][1][1]);  // 第二直线终点
        Point1 entryDir = { (PI1.x - P1.x) / distance(P1,PI1), (PI1.y - P1.y) / distance(P1,PI1) };//前切线方向单位向量
        Point1 entryDir_chuzhi;
        entryDir_chuzhi.x = -entryDir.y;
        entryDir_chuzhi.y = entryDir.x;

        Point1 exitDir = { (P2.x - PI1.x) / distance(PI1,P2), (P2.y - PI1.y) / distance(PI1,P2) };//后切线方向单位向量
        Point1 exitDir_chuzhi;
        exitDir_chuzhi.x = -exitDir.y;
        exitDir_chuzhi.y = exitDir.x;

        double delta = acos(entryDir.x * exitDir.x + entryDir.y * exitDir.y);
        if (entryDir.x * exitDir.y - entryDir.y * exitDir.x < 0) delta = -delta;

        // 生成几何元素
        std::vector<Point1> alignment;
        alignment.push_back(P1);

        double p1 = pow(lo1, 2) / (24 * R);  // 内移量(m)
        double q1 = lo1 / 2 - pow(lo1, 3) / (240 * pow(R, 2));  // 切线修正量(m)
        double T1 = (R + p1) * tan(abs(delta) / 2/* + beta0*/) + q1;

        double p2 = pow(lo2, 2) / (24 * R);  // 内移量(m)
        double q2 = lo2 / 2 - pow(lo2, 3) / (240 * pow(R, 2));  // 切线修正量(m)
        double T2 = (R + p2) * tan(abs(delta) / 2/* + beta0*/) + q2;

        double theta1 = calculateTangentAngle(P1.x, P1.y, PI1.x, PI1.y);
        double theta2 = calculateTangentAngle(PI1.x, PI1.y, P2.x, P2.y);

        Point1 PZH;
        PZH.x = PI1.x - T1 * cos(theta1);
        PZH.y = PI1.y - T1 * sin(theta1);

        alignmentElement line_en;
        line_en.name = "line";
        line_en.startPt = P1;
        line_en.endPt = PZH;
        line_en.R = 0;
        line_en.length = distance(P1, PZH);
        vec_alignmentElements.push_back(line_en);

        Vector3d pzh;
        pzh[0] = PZH.x;
        pzh[1] = PZH.y;
        pzh[2] = 0;
        lines_intersection.clear();
        lines_intersection.push_back(pzh);
        Vector3d intersection_push_r_et;//交点标注处，切线与小圆的交点
        intersection_push_r_et[0] = intersection[0] - 2.2 * entryDir.x;
        intersection_push_r_et[1] = intersection[1] - 2.2 * entryDir.y;
        intersection_push_r_et[2] = 0;
        lines_intersection.push_back(intersection_push_r_et);
        lines_intersections_op.push_back(lines_intersection);//优化后的切线
        
        if ((entryDir.x * entryDir_chuzhi.y - entryDir_chuzhi.x * entryDir.y) > 0)//标注向线路右边延申
        {
            entryDir_chuzhi.y = -entryDir_chuzhi.y;
            entryDir_chuzhi.x = -entryDir_chuzhi.x;
        }

        Vector3d pzh_end;
        pzh_end[0]= pzh[0]- entryDir_chuzhi.x*62;
        pzh_end[1] = pzh[1] - entryDir_chuzhi.y * 62;
        lines_intersection.clear();
        lines_intersection.push_back(pzh);
        lines_intersection.push_back(pzh_end);
        lines_intersections_vertical_op.push_back(lines_intersection);//优化后的切线
        
        double line1 = sqrt((pzh[0]-P1.x)* (pzh[0] - P1.x)+ (pzh[1] - P1.y) * (pzh[1] - P1.y));
        roads_distance += line1;
        lines_intersections_vertical_stakeID_op.push_back("ZH K" + to_string(int(roads_distance / 1000)) + "+" + QString::number(fmod(roads_distance, 1000), 'f', 4).toStdString());

        Vector3d first_100_s;
        Vector3d first_100_e;

        dis = yv_s;
        first_100_s[0] = P1.x + entryDir.x * dis;
        first_100_s[1] = P1.y + entryDir.y * dis;
        vector<Vector3d> first_100;
        first_100.push_back(first_100_s);
        first_100_e[0] = first_100_s[0] - entryDir_chuzhi.x * 3.6;
        first_100_e[1] = first_100_s[1] - entryDir_chuzhi.y * 3.6;
        first_100.push_back(first_100_e);
        lines_100m_vertical_op.push_back(first_100);
        s_100_n++;
        m_100_dis +=yv_s;
        if (s_100_n == 10)
        {
            int k = 0;
            if (int(m_100_dis / 1000) < m_100_dis / 1000)
                k = int(m_100_dis / 1000) + 1;
            else
                k = int(m_100_dis / 1000);

            lines_100m_vertical_stakeID_op.push_back("K"+to_string(k));
            s_100_n = 0;
        }
        else
        {
            lines_100m_vertical_stakeID_op.push_back(to_string(s_100_n));
        }

        double L1 = 0;
        if (i == 0)
        {
            L1 = sqrt((P1.x - PZH.x) * (P1.x - PZH.x) + (P1.y - PZH.y) * (P1.y - PZH.y));

        }
        else
        {
            L1 = sqrt((hz_x - PZH.x) * (hz_x - PZH.x) + (hz_y - PZH.y) * (hz_y - PZH.y));
        }

        while (1)
        {
            dis = dis + 100;
            if (dis > L1)
                break;
            Vector3d p100_s;
            Vector3d p100_e;
            p100_s[0] = first_100_s[0] + entryDir.x * 100;
            p100_s[1] = first_100_s[1] + entryDir.y * 100;
            vector<Vector3d> p100;
            p100.push_back(p100_s);

            p100_e[0] = p100_s[0] - entryDir_chuzhi.x * 3.6;
            p100_e[1] = p100_s[1] - entryDir_chuzhi.y * 3.6;
            p100.push_back(p100_e);
            lines_100m_vertical_op.push_back(p100);
            s_100_n++;
            m_100_dis +=100;
            if (s_100_n == 10)
            {
                int k = 0;
                if (int(m_100_dis / 1000) < m_100_dis / 1000)
                    k = int(m_100_dis / 1000) + 1;
                else
                    k = int(m_100_dis / 1000);

                lines_100m_vertical_stakeID_op.push_back("K" + to_string(k));
                s_100_n = 0;
            }
            else
            {
                lines_100m_vertical_stakeID_op.push_back(to_string(s_100_n));
            }
            first_100_s[0] = p100_s[0];
            first_100_s[1] = p100_s[1];
        }
        yv_s = 100 - (L1 - (dis-100));
        double line_end = L1 - (dis - 100);

        //std::cout << PZH.x << "    " << PZH.y << std::endl;

        //std::cout << sqrt((PZH.x - P1.x) * (PZH.x - P1.x) + (PZH.y - P1.y) * (PZH.y - P1.y)) << std::endl;

        alignment.push_back(PZH);

        // 2. 入口缓和曲线（Fresnel积分精确计算）
        double A1 = sqrt(R * lo1);

        bool dir = false;
        Point1 forward_dir;
        forward_dir.x = lines_points[i + 1][1][0] - lines_points[i][0][0];
        forward_dir.y = lines_points[i + 1][1][1] - lines_points[i][0][1];
        if ((entryDir.x * forward_dir.y - forward_dir.x * entryDir.y) < 0)
            dir = false;
        if ((entryDir.x * forward_dir.y - forward_dir.x * entryDir.y) > 0)
            dir = true;
        auto clothoid1 = generateClothoid(A1, PZH, entryDir, lo1, dir, 0.5);

        double dir_sign = dir ? 1.0 : -1.0; // 方向系数

        int spr_n = 0;
        dis = yv_s;
        //std::cout << "yv_s:" << yv_s << "lo1:" << lo1 << endl;
        if (yv_s < lo1)
        {
            double l = dis;
            double x = l - pow(l, 5) / (40 * pow(A1, 4));
            double y = dir_sign * (pow(l, 3) / (6 * A1 * A1) - pow(l, 7) / (336 * pow(A1, 6)));
            /*}*/

            // 坐标变换
            Point1 p;
            p.x = PZH.x + x * entryDir.x - y * entryDir.y;
            p.y = PZH.y + x * entryDir.y + y * entryDir.x;

            double l_1 = dis + 1;
            double x_1 = l_1 - pow(l_1, 5) / (40 * pow(A1, 4));
            double y_1 = dir_sign * (pow(l_1, 3) / (6 * A1 * A1) - pow(l_1, 7) / (336 * pow(A1, 6)));
            /*}*/

            // 坐标变换
            Point1 p1;
            p1.x = PZH.x + x_1 * entryDir.x - y_1 * entryDir.y;
            p1.y = PZH.y + x_1 * entryDir.y + y_1 * entryDir.x;


            Vector3d p100_s;
            Vector3d p100_e;
            p100_s[0] = p.x;
            p100_s[1] = p.y;
            vector<Vector3d> p100;
            p100.push_back(p100_s);

           /* double ang = dis * dis / (2 * A1 * A1);*/
            Vector3d qiexian;
           /* qiexian[0] = cos(ang);
            qiexian[1] = sin(ang);
            qiexian[2] = 0;*/
            qiexian[0] = p1.x - p.x;
            qiexian[1] = p1.y - p.y;
            qiexian[2] = 0;

            Vector3d qiexian_chuixian;
            qiexian_chuixian[0] = -qiexian[1];
            qiexian_chuixian[1] = qiexian[0];

            if ((entryDir.x * qiexian_chuixian[1] - qiexian_chuixian[0] * entryDir.y) > 0)
            {
                qiexian_chuixian[0] = -qiexian_chuixian[0];
                qiexian_chuixian[1] = -qiexian_chuixian[1];
            }

            p100_e[0] = p100_s[0] - qiexian_chuixian[0] * 3.6;
            p100_e[1] = p100_s[1] - qiexian_chuixian[1] * 3.6;
            p100.push_back(p100_e);
            lines_100m_vertical_op.push_back(p100);
            s_100_n++;
            m_100_dis +=yv_s;
            if (s_100_n == 10)
            {
                int k = 0;
                if (int(m_100_dis / 1000) < m_100_dis / 1000)
                    k = int(m_100_dis / 1000) + 1;
                else
                    k = int(m_100_dis / 1000);

                lines_100m_vertical_stakeID_op.push_back("K" + to_string(k));
                s_100_n = 0;
            }
            else
            {
                lines_100m_vertical_stakeID_op.push_back(to_string(s_100_n));
            }

            if (dis + 100 > lo1)
            {
                yv_s = 100 - (lo1-dis);
            }
        }
        else
        {
            yv_s =  100 -line_end-lo1;
        }

        while (1)
        {
            dis = dis + 100;
            if (dis > lo1)
                break;
            double l = dis;
            double x = l - pow(l, 5) / (40 * pow(A1, 4));
            double y = dir_sign * (pow(l, 3) / (6 * A1 * A1) - pow(l, 7) / (336 * pow(A1, 6)));
            /*}*/

            // 坐标变换
            Point1 p;
            p.x = PZH.x + x * entryDir.x - y * entryDir.y;
            p.y = PZH.y + x * entryDir.y + y * entryDir.x;

            double l_1 = dis + 1;
            double x_1 = l_1 - pow(l_1, 5) / (40 * pow(A1, 4));
            double y_1 = dir_sign * (pow(l_1, 3) / (6 * A1 * A1) - pow(l_1, 7) / (336 * pow(A1, 6)));
            /*}*/

            // 坐标变换
            Point1 p1;
            p1.x = PZH.x + x_1 * entryDir.x - y_1 * entryDir.y;
            p1.y = PZH.y + x_1 * entryDir.y + y_1 * entryDir.x;

            Vector3d p100_s;
            Vector3d p100_e;
            p100_s[0] = p.x;
            p100_s[1] = p.y;
            vector<Vector3d> p100;
            p100.push_back(p100_s);

            /*double ang = dis * dis / (2 * A1 * A1);*/
            Vector3d qiexian;
            /*qiexian[0] = cos(ang);
            qiexian[1] = sin(ang);
            qiexian[2] = 0;*/

            qiexian[0] = p1.x - p.x;
            qiexian[1] = p1.y - p.y;
            qiexian[2] = 0;

            Vector3d qiexian_chuixian;
            qiexian_chuixian[0] = -qiexian[1];
            qiexian_chuixian[1] = qiexian[0];

            if ((entryDir.x * qiexian_chuixian[1] - qiexian_chuixian[0] * entryDir.y) > 0)
            {
                qiexian_chuixian[0] = -qiexian_chuixian[0];
                qiexian_chuixian[1] = -qiexian_chuixian[1];
            }

            p100_e[0] = p100_s[0] - qiexian_chuixian[0] * 3.6;
            p100_e[1] = p100_s[1] - qiexian_chuixian[1] * 3.6;
            p100.push_back(p100_e);
            lines_100m_vertical_op.push_back(p100);
            s_100_n++;
            m_100_dis +=100;

            if (s_100_n == 10)
            {
                int k = 0;
                if (int(m_100_dis / 1000) < m_100_dis / 1000)
                    k = int(m_100_dis / 1000) + 1;
                else
                    k = int(m_100_dis / 1000);

                lines_100m_vertical_stakeID_op.push_back("K" + to_string(k));
                s_100_n = 0;
            }
            else
            {
                lines_100m_vertical_stakeID_op.push_back(to_string(s_100_n));
            }
           
            yv_s = 100 - (lo1 - dis);
        }
       
        alignment.insert(alignment.end(), clothoid1.begin(), clothoid1.end());

        alignments.push_back(alignment);
         
        int num = alignment.size();
        Point1 PHY;
        PHY.x = alignment[num - 1].x;
        PHY.y = alignment[num - 1].y;

        alignmentElement  spiral_en;
        spiral_en.name = "spiral";
        spiral_en.startPt = PZH;
        spiral_en.endPt = PHY;
        spiral_en.R = 0;
        spiral_en.length = lo1;
        spiral_en.A = A1;
        spiral_en.dir_sign = dir_sign;
        spiral_en.entryDir = entryDir;
        vec_alignmentElements.push_back(spiral_en);

        //std::cout << "PHY.x:" << PHY.x << "   " << "PHY.y:" << PHY.y << endl;
      
        Point1 PHZ;
        PHZ.x = PI1.x + T2 * cos(theta2);
        PHZ.y = PI1.y + T2 * sin(theta2);
        //std::cout << "PHZ.x :" << PHZ.x << "   " << "PHZ.y :" << PHZ.y << endl;
        hz_x = PHZ.x;
        hz_y = PHZ.y;

        Vector3d phz;
        phz[0] = PHZ.x;
        phz[1] = PHZ.y;
        phz[2] = 0;
        lines_intersection.clear();
        Vector3d intersection_push_r_ex;//交点标注处，切线与小圆的交点
        intersection_push_r_ex[0] = intersection[0] + 2.2 * exitDir.x;
        intersection_push_r_ex[1] = intersection[1] + 2.2 * exitDir.y;
        intersection_push_r_ex[2] = 0;
        lines_intersection.push_back(intersection_push_r_ex);
        lines_intersection.push_back(phz);
        lines_intersections_op.push_back(lines_intersection);//优化后的标注

        if ((exitDir.x * exitDir_chuzhi.y - exitDir_chuzhi.x * exitDir.y) > 0)//标注向线路右边延申
        {
            exitDir_chuzhi.y = -exitDir_chuzhi.y;
            exitDir_chuzhi.x = -exitDir_chuzhi.x;
        }

        lines_points[i + 1][0][0] = PHZ.x;
        lines_points[i + 1][0][1] = PHZ.y;
        /*********************************************************************/

        Point1 exitDir_fu;
        exitDir_fu.x = -exitDir.x;
        exitDir_fu.y = -exitDir.y;
        double A2 = sqrt(R * lo2);

        bool dir2 = true;
        Point1 forward_dir2;
        forward_dir2.x = -(lines_points[i + 1][1][0] - lines_points[i][0][0]);
        forward_dir2.y = -(lines_points[i + 1][1][1] - lines_points[i][0][1]);
        if ((exitDir_fu.x * forward_dir2.y - forward_dir2.x * exitDir_fu.y) < 0)
            dir2 = false;
        if ((exitDir_fu.x * forward_dir2.y - forward_dir2.x * exitDir_fu.y) > 0)
            dir2 = true;
        //std::cout << dir2 << endl;
        double dir_sign2 = dir2 ? 1.0 : -1.0; // 方向系数
        //std::cout << dir_sign2 << endl;
        auto clothoid2 = generateClothoid(A2, PHZ, exitDir_fu, lo2, dir2, 0.5);
        num = clothoid2.size();
        Point1 PYH;
        PYH.x = clothoid2[num - 1].x;
        PYH.y = clothoid2[num - 1].y;
        //std::cout << "PYH.x:" << PHY.x << "   " << "PYH.y:" << PHY.y << endl;
        
        std::reverse(clothoid2.begin(), clothoid2.end());
        std::vector<Point1> alignment2;
        alignment2.insert(alignment2.end(), clothoid2.begin(), clothoid2.end());

        alignments.push_back(alignment2);

        double x1 = PHY.x, y1 = PHY.y;//起点
        double x3 = PYH.x, y3 = PYH.y;//终点
        double x_m = (x1 + x3) / 2, y_m = (y1 + y3) / 2;
        double d = sqrt((x1 - x3) * (x1 - x3) + (y1 - y3) * (y1 - y3));
        double Le = sqrt(R * R - (d / 2) * (d / 2));

        //std::cout << PHY.x << " " << PHY.y << endl;
        //std::cout << PYH.x << " " << PYH.y << endl;

        Point1 p1_p3;
        p1_p3.x = x3 - x1;
        p1_p3.y = y3 - y1;
        Point1 p1_p3_nor;
        p1_p3_nor.x = -p1_p3.y;
        p1_p3_nor.y = p1_p3.x;
        if ((entryDir.x * p1_p3_nor.x + entryDir.y * p1_p3_nor.y) > 0)
        {
            p1_p3_nor.x = -p1_p3_nor.x;
            p1_p3_nor.y = -p1_p3_nor.y;
        }//保证偏向 和切线 钝角
        Point1 p1_p3_nor_1;
        p1_p3_nor_1.x = p1_p3_nor.x / sqrt(p1_p3_nor.x * p1_p3_nor.x + p1_p3_nor.y * p1_p3_nor.y);
        p1_p3_nor_1.y = p1_p3_nor.y / sqrt(p1_p3_nor.x * p1_p3_nor.x + p1_p3_nor.y * p1_p3_nor.y);

        double cx, cy;//圆心
        double r = R;
        cx = x_m + p1_p3_nor_1.x * Le;
        cy = y_m + p1_p3_nor_1.y * Le;

        Vector3d s_c;
        Vector3d e_c;
        s_c[0] = cx - PHY.x;
        s_c[1] = cy - PHY.y;
        e_c[0] = cx - PYH.x;
        e_c[1] = cy - PYH.y;
        double sc = sqrt(s_c[0] * s_c[0] + s_c[1] * s_c[1]);
        double ec = sqrt(e_c[0] * e_c[0] + e_c[1] * e_c[1]);

        if ((entryDir.x * p1_p3_nor.y - p1_p3_nor.x * entryDir.y) > 0)//标注向线路右边延申
        {
            s_c[0] = -s_c[0] / sc;
            s_c[1] = -s_c[1] / sc;
            e_c[0] = -e_c[0] / ec;
            e_c[1] = -e_c[1] / ec;
        }
        else
        {
            s_c[0] = s_c[0] / sc;
            s_c[1] = s_c[1] / sc;
            e_c[0] = e_c[0] / ec;
            e_c[1] = e_c[1] / ec;
        }
       
        Vector3d phy;
        Vector3d phy_end;
        phy[0] = PHY.x;
        phy[1] = PHY.y;
        phy_end[0] = PHY.x- s_c[0]*62;
        phy_end[1] = PHY.y - s_c[1] * 62;
        lines_intersection.clear();
        lines_intersection.push_back(phy);
        lines_intersection.push_back(phy_end);
        lines_intersections_vertical_op.push_back(lines_intersection);//优化后的切线
        roads_distance += lo1;
        lines_intersections_vertical_stakeID_op.push_back("HY K" + to_string(int(roads_distance / 1000)) + "+" + QString::number(fmod(roads_distance, 1000), 'f', 4).toStdString());

        //计算圆弧起始角和终止角 (弧度) 函数绘制是逆时针方向 但实际线路可能是顺序针，要注意调整
        double endAngle = 0;
        double startAngle = 0;
        bool isCCW = false;
        if ((entryDir.x * p1_p3.y - p1_p3.x * entryDir.y) < 0)//右偏.顺时针，要颠倒起始角度
        {
            endAngle = std::atan2(y1 - cy, x1 - cx) * 180.0 / M_PI;
            startAngle = std::atan2(y3 - cy, x3 - cx) * 180.0 / M_PI;
            isCCW = false;
        }
        if ((entryDir.x * p1_p3.y - p1_p3.x * entryDir.y) > 0)//左偏，逆时针
        {
            startAngle = std::atan2(y1 - cy, x1 - cx) * 180.0 / M_PI;
            endAngle = std::atan2(y3 - cy, x3 - cx) * 180.0 / M_PI;
            isCCW = true;
        }


        double arc_length = 0;
        double ang_arc = abs(std::atan2(y1 - cy, x1 - cx) - std::atan2(y3 - cy, x3 - cx));
        if (ang_arc > PI)
        {
            arc_length = r * abs(2*PI-ang_arc);//圆弧长度
        }
        else
        {
            arc_length = r * abs(ang_arc);//圆弧长度
        }

        alignmentElement  arc_;
        arc_.name = "arc";
        arc_.startPt = PHY;
        arc_.endPt = PYH;
        arc_.R = R;
        arc_.length = arc_length;
        arc_.intersection = intersection;
        arc_.isCCW = isCCW;
        arc_.center.x = cx;
        arc_.center.y = cy;
        vec_alignmentElements.push_back(arc_);

        alignmentElement  spiral_ex;
        spiral_ex.name = "spiral";
        spiral_ex.startPt = PYH;
        spiral_ex.endPt = PHZ;
        spiral_ex.R = 0;
        spiral_ex.length = lo2;
        spiral_ex.A = A2;
        spiral_ex.dir_sign = dir_sign2;
        spiral_ex.entryDir = exitDir_fu;
        vec_alignmentElements.push_back(spiral_ex);

        dis = yv_s;
        while (1)
        {
            if (dis > arc_length)
                break;
            double theta0 = atan2(PHY.y - cy, PHY.x - cx);
            double theta = theta0 + (isCCW ? 1 : -1) * dis / R;

            Point p;
            p.x = cx + R * cos(theta);
            p.y = cy + R * sin(theta);

            Vector3d p100_s;
            Vector3d p100_e;
            p100_s[0] = p.x;
            p100_s[1] = p.y;
            vector<Vector3d> p100;
            p100.push_back(p100_s);

            Vector3d qiexian_chuixian;
            qiexian_chuixian[0] = (cx - p100_s[0]) / sqrt((cx - p100_s[0]) * (cx - p100_s[0]) + (cy - p100_s[1]) * (cy - p100_s[1]));
            qiexian_chuixian[1] = (cy - p100_s[1]) / sqrt((cx - p100_s[0]) * (cx - p100_s[0]) + (cy - p100_s[1]) * (cy - p100_s[1]));
            qiexian_chuixian[2] = 0;
            if ((entryDir.x * qiexian_chuixian[1] - qiexian_chuixian[0] * entryDir.y) > 0)
            {
                qiexian_chuixian[0] = -qiexian_chuixian[0];
                qiexian_chuixian[1] = -qiexian_chuixian[1];
            }

            p100_e[0] = p100_s[0] - qiexian_chuixian[0] * 3.6;
            p100_e[1] = p100_s[1] - qiexian_chuixian[1] * 3.6;
            p100.push_back(p100_e);
            lines_100m_vertical_op.push_back(p100);
            s_100_n++;
            if (dis == yv_s)
                m_100_dis +=yv_s;
            else
            {
                m_100_dis +=100;
            }
            if (s_100_n == 10)
            {
                int k = 0;
                if (int(m_100_dis / 1000) < m_100_dis / 1000)
                    k = int(m_100_dis / 1000) + 1;
                else
                    k = int(m_100_dis / 1000);

                lines_100m_vertical_stakeID_op.push_back("K" + to_string(k));
                s_100_n = 0;
            }
            else
            {
                lines_100m_vertical_stakeID_op.push_back(to_string(s_100_n));
            }
            dis = dis + 100;
        }
        yv_s = 100 - (arc_length - (dis - 100));
        double arc_end = arc_length - (dis - 100);

        dis = (lo2 - yv_s);
        if (yv_s < lo2)
        {
            double l = dis;
            double x = l - pow(l, 5) / (40 * pow(A2, 4));
            double y = dir_sign2 * (pow(l, 3) / (6 * A2 * A2) - pow(l, 7) / (336 * pow(A2, 6)));
            /*}*/

            // 坐标变换
            Point1 p;
            p.x = PHZ.x + x * exitDir_fu.x - y * exitDir_fu.y;
            p.y = PHZ.y + x * exitDir_fu.y + y * exitDir_fu.x;

            double l_1 = dis - 1;
            double x_1 = l_1 - pow(l_1, 5) / (40 * pow(A2, 4));
            double y_1 = dir_sign2 * (pow(l_1, 3) / (6 * A2 * A2) - pow(l_1, 7) / (336 * pow(A2, 6)));
            /*}*/

            // 坐标变换
            Point1 p1;
            p1.x = PHZ.x + x_1 * exitDir_fu.x - y_1 * exitDir_fu.y;
            p1.y = PHZ.y + x_1 * exitDir_fu.y + y_1 * exitDir_fu.x;


            Vector3d p100_s;
            Vector3d p100_e;
            p100_s[0] = p.x;
            p100_s[1] = p.y;
            vector<Vector3d> p100;
            p100.push_back(p100_s);

            /* double ang = dis * dis / (2 * A1 * A1);*/
            Vector3d qiexian;
            /* qiexian[0] = cos(ang);
             qiexian[1] = sin(ang);
             qiexian[2] = 0;*/
            qiexian[0] = p1.x - p.x;
            qiexian[1] = p1.y - p.y;
            qiexian[2] = 0;

            Vector3d qiexian_chuixian;
            qiexian_chuixian[0] = -qiexian[1];
            qiexian_chuixian[1] = qiexian[0];

            if ((exitDir.x * qiexian_chuixian[1] - qiexian_chuixian[0] * exitDir.y) > 0)
            {
                qiexian_chuixian[0] = -qiexian_chuixian[0];
                qiexian_chuixian[1] = -qiexian_chuixian[1];
            }

            p100_e[0] = p100_s[0] - qiexian_chuixian[0] * 3.6;
            p100_e[1] = p100_s[1] - qiexian_chuixian[1] * 3.6;
            p100.push_back(p100_e);
            lines_100m_vertical_op.push_back(p100);
            s_100_n++;
            m_100_dis +=yv_s;
            if (s_100_n == 10)
            {
                int k = 0;
                if (int(m_100_dis / 1000) < m_100_dis / 1000)
                    k = int(m_100_dis / 1000) + 1;
                else
                    k = int(m_100_dis / 1000);

                lines_100m_vertical_stakeID_op.push_back("K" + to_string(k));
                s_100_n = 0;
            }
            else
            {
                lines_100m_vertical_stakeID_op.push_back(to_string(s_100_n));
            }

            if (dis - 100 < 0)
                yv_s = 100 - (dis);
        }
        else
        {
            yv_s = 100 - arc_end-lo2;
        }

        while (1)
        {
            dis = dis-100;
            if (dis<0)
            {
                break;
            }
            double l = dis;
            double x = l - pow(l, 5) / (40 * pow(A2, 4));
            double y = dir_sign2 * (pow(l, 3) / (6 * A2 * A2) - pow(l, 7) / (336 * pow(A2, 6)));
            /*}*/

            // 坐标变换
            Point1 p;
            p.x = PHZ.x + x * exitDir_fu.x - y * exitDir_fu.y;
            p.y = PHZ.y + x * exitDir_fu.y + y * exitDir_fu.x;

            double l_1 = dis - 1;
            double x_1 = l_1 - pow(l_1, 5) / (40 * pow(A2, 4));
            double y_1 = dir_sign2 * (pow(l_1, 3) / (6 * A2 * A2) - pow(l_1, 7) / (336 * pow(A2, 6)));
            /*}*/

            // 坐标变换
            Point1 p1;
            p1.x = PHZ.x + x_1 * exitDir_fu.x - y_1 * exitDir_fu.y;
            p1.y = PHZ.y + x_1 * exitDir_fu.y + y_1 * exitDir_fu.x;


            Vector3d p100_s;
            Vector3d p100_e;
            p100_s[0] = p.x;
            p100_s[1] = p.y;
            vector<Vector3d> p100;
            p100.push_back(p100_s);

            /* double ang = dis * dis / (2 * A1 * A1);*/
            Vector3d qiexian;
            /* qiexian[0] = cos(ang);
             qiexian[1] = sin(ang);
             qiexian[2] = 0;*/
            qiexian[0] = p1.x - p.x;
            qiexian[1] = p1.y - p.y;
            qiexian[2] = 0;

            Vector3d qiexian_chuixian;
            qiexian_chuixian[0] = -qiexian[1];
            qiexian_chuixian[1] = qiexian[0];

            if ((exitDir.x * qiexian_chuixian[1] - qiexian_chuixian[0] * exitDir.y) > 0)
            {
                qiexian_chuixian[0] = -qiexian_chuixian[0];
                qiexian_chuixian[1] = -qiexian_chuixian[1];
            }

            p100_e[0] = p100_s[0] - qiexian_chuixian[0] * 3.6;
            p100_e[1] = p100_s[1] - qiexian_chuixian[1] * 3.6;
            p100.push_back(p100_e);
            lines_100m_vertical_op.push_back(p100);
            s_100_n++;
            m_100_dis +=100;
            if (s_100_n == 10)
            {
                int k = 0;
                if (int(m_100_dis / 1000) < m_100_dis / 1000)
                    k = int(m_100_dis / 1000) + 1;
                else
                    k = int(m_100_dis / 1000);

                lines_100m_vertical_stakeID_op.push_back("K" + to_string(k));
                s_100_n = 0;
            }
            else
            {
                lines_100m_vertical_stakeID_op.push_back(to_string(s_100_n));
            }
            yv_s = 100 - (dis);
        }
       
        Vector3d pyh;
        Vector3d pyh_end;
        pyh[0] = PYH.x;
        pyh[1] = PYH.y;
        pyh_end[0] = PYH.x - e_c[0] * 62;
        pyh_end[1] = PYH.y - e_c[1] * 62;
        lines_intersection.clear();
        lines_intersection.push_back(pyh);
        lines_intersection.push_back(pyh_end);
        lines_intersections_vertical_op.push_back(lines_intersection);//优化后的切线
        roads_distance += arc_length;
        lines_intersections_vertical_stakeID_op.push_back("YH K" + to_string(int(roads_distance / 1000)) + "+" + QString::number(fmod(roads_distance, 1000), 'f', 4).toStdString());

        Vector3d phz_end;
        phz_end[0] = phz[0] - exitDir_chuzhi.x * 62;
        phz_end[1] = phz[1] - exitDir_chuzhi.y * 62;
        lines_intersection.clear();
        lines_intersection.push_back(phz);
        lines_intersection.push_back(phz_end);
        lines_intersections_vertical_op.push_back(lines_intersection);//优化后的切线
        roads_distance += lo2;
        lines_intersections_vertical_stakeID_op.push_back("HZ K" + to_string(int(roads_distance / 1000)) + "+" + QString::number(fmod(roads_distance, 1000), 'f', 4).toStdString());

        arc arc1(cx, cy, r, startAngle, endAngle);
        arcs.push_back(arc1);
        double intersection2center_ang = atan2(cy- intersection[1], cx - intersection[0]);
        la_po.ang = intersection2center_ang;
        label_vec_JD.push_back(la_po);
        /*****************************************************************************************************************************/

        double jiazhixian = 0;
        if (i + 2 < lines_points.size())
        {
            Vector3d intersection2;
            intersection2 = intersectionOflines(lines_coefficients[i+1], lines_coefficients[i + 2]);

            Point1 P1(lines_points[i+1][0][0], lines_points[i+1][0][1]);      // 第一直线起点
            Point1 PI1(intersection2[0], intersection2[1]);    // 交点（IP）
            Point1 P2(lines_points[i + 2][1][0], lines_points[i + 2][1][1]);  // 第二直线终点
            Point1 entryDir = { (PI1.x - P1.x) / distance(P1,PI1), (PI1.y - P1.y) / distance(P1,PI1) };//前切线方向单位向量
            Point1 entryDir_chuzhi;
            entryDir_chuzhi.x = -entryDir.y;
            entryDir_chuzhi.y = entryDir.x;

            Point1 exitDir = { (P2.x - PI1.x) / distance(PI1,P2), (P2.y - PI1.y) / distance(PI1,P2) };//后切线方向单位向量
            Point1 exitDir_chuzhi;
            exitDir_chuzhi.x = -exitDir.y;
            exitDir_chuzhi.y = exitDir.x;

            double delta = acos(entryDir.x * exitDir.x + entryDir.y * exitDir.y);
            if (entryDir.x * exitDir.y - entryDir.y * exitDir.x < 0) delta = -delta;

            double p1 = pow(lo1, 2) / (24 * R);  // 内移量(m)
            double q1 = lo1 / 2 - pow(lo1, 3) / (240 * pow(R, 2));  // 切线修正量(m)
            double T1 = (R + p1) * tan(abs(delta) / 2/* + beta0*/) + q1;
            double theta1 = calculateTangentAngle(P1.x, P1.y, PI1.x, PI1.y);
           
            Point1 PZH2;
            PZH2.x = PI1.x - T1 * cos(theta1);
            PZH2.y = PI1.y - T1 * sin(theta1);

            jiazhixian = sqrt((PZH2.x- PHZ.x)* (PZH2.x - PHZ.x)+ (PZH2.y - PHZ.y) * (PZH2.y - PHZ.y));
            jiazhixian_vec.push_back(jiazhixian);

            int jizhixian_vec_size = jiazhixian_vec.size();
            double before_jizhixian_length = jiazhixian_vec[jizhixian_vec_size - 2];
            double start_dis = roads_length + before_jizhixian_length;
            double end_dis = lo1 + arc_length + lo2+ start_dis;
            roads_length = end_dis;
            out_txt_file_alignmets
                << i + 2//交点号
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << intersection[0] + mycloud->offset.x() << " "//交点x
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << intersection[1] + mycloud->offset.y() << " "//交点y
                << setw(20) << setiosflags(ios::fixed) << setprecision(6) << decimalToDMS_(ang)<< " "//偏角 左偏为负 右偏为正
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << R << " "//曲线半径
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << lo1 << " "//前缓和曲线
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << lo2 << " "//后缓和曲线
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << T1 << " "//前切线长
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << T2 << " "//后切线长
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << lo1 + arc_length + lo2 << " "//曲线长
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << jiazhixian << " "//夹直线长
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << CKGbk << " "//起点里程冠号
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << start_dis << " "//起点里程
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << CKGbk << " "//终点里程冠号
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << end_dis << " "//终点里程
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//内业断链
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//附注
                << endl;

            out_txt_file_alignmets_utf8
                << i + 2//交点号
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << intersection[0] + mycloud->offset.x() << " "//交点x
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << intersection[1] + mycloud->offset.y() << " "//交点y
                << setw(20) << setiosflags(ios::fixed) << setprecision(6) << decimalToDMS_(ang) << " "//偏角 左偏为负 右偏为正
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << R << " "//曲线半径
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << lo1 << " "//前缓和曲线
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << lo2 << " "//后缓和曲线
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << T1 << " "//前切线长
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << T2 << " "//后切线长
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << lo1 + arc_length + lo2 << " "//曲线长
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << jiazhixian << " "//夹直线长
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << "CK" << " "//起点里程冠号
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << start_dis << " "//起点里程
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << "CK" << " "//终点里程冠号
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << end_dis << " "//终点里程
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//内业断链
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//附注
                << endl;

        }
        else
        {
            jiazhixian = distance(PI1,P2)- T2;
            jiazhixian_vec.push_back(jiazhixian);

            int jizhixian_vec_size = jiazhixian_vec.size();
            double before_jizhixian_length = jiazhixian_vec[jizhixian_vec_size - 2];
            double start_dis = roads_length + before_jizhixian_length;
            double end_dis = lo1 + arc_length + lo2+start_dis;
            roads_length = end_dis;
            out_txt_file_alignmets
                << i + 2//交点号
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << intersection[0] + mycloud->offset.x() << " "//交点x
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << intersection[1] + mycloud->offset.y() << " "//交点y
                << setw(20) << setiosflags(ios::fixed) << setprecision(6) << decimalToDMS_(ang) << " "//偏角 左偏为负 右偏为正
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << R << " "//曲线半径
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << lo1 << " "//前缓和曲线
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << lo2 << " "//后缓和曲线
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << T1 << " "//前切线长
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << T2 << " "//后切线长
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << lo1 + arc_length + lo2 << " "//曲线长
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << jiazhixian << " "//夹直线长
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << CKGbk << " "//起点里程冠号
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << start_dis << " "//起点里程
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << CKGbk << " "//终点里程冠号
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << end_dis << " "//终点里程
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//内业断链
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//附注
                << endl;

            out_txt_file_alignmets_utf8
                << i + 2//交点号
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << intersection[0] + mycloud->offset.x() << " "//交点x
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << intersection[1] + mycloud->offset.y() << " "//交点y
                << setw(20) << setiosflags(ios::fixed) << setprecision(6) << decimalToDMS_(ang) << " "//偏角 左偏为负 右偏为正
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << R << " "//曲线半径
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << lo1 << " "//前缓和曲线
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << lo2 << " "//后缓和曲线
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << T1 << " "//前切线长
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << T2 << " "//后切线长
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << lo1 + arc_length + lo2 << " "//曲线长
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << jiazhixian << " "//夹直线长
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << "CK" << " "//起点里程冠号
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << start_dis << " "//起点里程
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << "CK" << " "//终点里程冠号
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << end_dis << " "//终点里程
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//内业断链
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//附注
                << endl;

        }

        //圆弧半径等标注
        Vector3d mid = (phy + pyh) / 2;
        Vector3d mid2intersection_direction = intersection - mid;
        Vector3d mid2intersection_direction_nor;
        mid2intersection_direction_nor[0] = mid2intersection_direction[0] / sqrt(mid2intersection_direction[0] * mid2intersection_direction[0] + mid2intersection_direction[1] * mid2intersection_direction[1]);
        mid2intersection_direction_nor[1] = mid2intersection_direction[1] / sqrt(mid2intersection_direction[0] * mid2intersection_direction[0] + mid2intersection_direction[1] * mid2intersection_direction[1]);
        mid2intersection_direction_nor[2] = 0;
        //圆弧半径等标注标签

        vector<label_points>biaozhu;
        for (int i = 0; i < label_texts.size(); i++)
        {
            label_points la_po;
            la_po.point_3D.x() = intersection[0] + 150 * mid2intersection_direction_nor[0];
            la_po.point_3D.y() = intersection[1] + 150 * mid2intersection_direction_nor[1] - i * 9;
            la_po.point_3D.z() = intersection[2] + 150 * mid2intersection_direction_nor[2];
            la_po.label_text = label_texts[i];
            Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(la_po.point_3D);
            QLabel* label = new QLabel(this->renderWidget_);
            label->setAttribute(Qt::WA_TranslucentBackground, true);
            label->setText(la_po.label_text);
            label->setGeometry(label_Pos.x() - 1, label_Pos.y() + 1, 150, 30);
            QFont font("Arial", 10);
            label->setFont(font);
            la_po.label = label;
            la_po.ang = intersection2center_ang;
            biaozhu.push_back(la_po);
        }
        label_vec_biazhu.push_back(biaozhu);


        if (optimization_flag == 1)
        {
            pcl::PointCloud<pcl::PointXYZ>::Ptr start_end_1(new pcl::PointCloud<pcl::PointXYZ>);
            startPt.x = PZH.x;
            startPt.y = PZH.y;
            start_end_1->push_back(startPt);
            start_end_1->push_back(endPt);
            renderWidget_->addLines(start_end_1, "before" + QString::number(i), 255, 20, 147, 1);//绘制切线

            startPt.x = intersection[0];
            startPt.y = intersection[1];
            startPt.z = 0;
            lines_intersection.clear();
            lines_intersection.push_back(intersection);
            endPt.x = PHZ.x;
            endPt.y = PHZ.y;
            endPt.z = 0;
            lines_intersection.push_back(lines_points[i + 1][0]);
            lines_intersections.push_back(lines_intersection);

            pcl::PointCloud<pcl::PointXYZ>::Ptr start_end_2(new pcl::PointCloud<pcl::PointXYZ>);
            start_end_2->push_back(startPt);
            start_end_2->push_back(endPt);
            renderWidget_->addLines(start_end_2, "after" + QString::number(i), 255, 20, 147, 1);//绘制切线
        }
    }


    double lines_number = lines_points.size();
    int jizhixian_vec_size = jiazhixian_vec.size();
    double before_jizhixian_length = jiazhixian_vec[jizhixian_vec_size - 1];
    double start_dis = roads_length + before_jizhixian_length;
    double end_dis = start_dis;
    roads_length = end_dis;

    Point1 end;
    end.x = lines_points[lines_number - 1][1][0];
    end.y = lines_points[lines_number - 1][1][1];
    int alignments_size = alignments.size();
    alignments[alignments_size-1].push_back(end);

    out_txt_file_alignmets
        << lines_points.size()+1//交点号
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << lines_points[lines_number - 1][1][0] + mycloud->offset.x() << " "//交点x
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << lines_points[lines_number - 1][1][1] + mycloud->offset.y() << " "//交点y
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//偏角 左偏为负 右偏为正
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//曲线半径
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//前缓和曲线
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//后缓和曲线
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//前切线长
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//后切线长
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//曲线长
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//夹直线长
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << CKGbk << " "//起点里程冠号
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << start_dis << " "//起点里程
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << CKGbk << " "//终点里程冠号
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << end_dis << " "//终点里程
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//内业断链
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//附注
        << endl;

    out_txt_file_alignmets_utf8
        << lines_points.size() + 1//交点号
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << lines_points[lines_number - 1][1][0] + mycloud->offset.x() << " "//交点x
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << lines_points[lines_number - 1][1][1] + mycloud->offset.y() << " "//交点y
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//偏角 左偏为负 右偏为正
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//曲线半径
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//前缓和曲线
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//后缓和曲线
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//前切线长
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//后切线长
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//曲线长
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//夹直线长
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << "CK" << " "//起点里程冠号
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << start_dis << " "//起点里程
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << "CK" << " "//终点里程冠号
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << end_dis << " "//终点里程
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//内业断链
        << setw(20) << setiosflags(ios::fixed) << setprecision(4) << 0 << " "//附注
        << endl;

    exitDir.x = (lines_points[lines_number - 1][1][0] - lines_points[lines_number - 1][0][0]) /
        sqrt((lines_points[lines_number - 1][0][0] - lines_points[lines_number - 1][1][0])*
            (lines_points[lines_number - 1][0][0] - lines_points[lines_number - 1][1][0])+
            (lines_points[lines_number - 1][0][1] - lines_points[lines_number - 1][1][1])*
            (lines_points[lines_number - 1][0][1] - lines_points[lines_number - 1][1][1]));
    exitDir.y = (lines_points[lines_number - 1][1][1] - lines_points[lines_number - 1][0][1]) /
        sqrt((lines_points[lines_number - 1][0][0] - lines_points[lines_number - 1][1][0]) *
            (lines_points[lines_number - 1][0][0] - lines_points[lines_number - 1][1][0]) +
            (lines_points[lines_number - 1][0][1] - lines_points[lines_number - 1][1][1]) *
            (lines_points[lines_number - 1][0][1] - lines_points[lines_number - 1][1][1]));

    exitDir_chuzhi.x = -exitDir.y;
    exitDir_chuzhi.y = exitDir.x;

    if ((exitDir.x * exitDir_chuzhi.y - exitDir_chuzhi.x * exitDir.y) > 0)
    {
        exitDir_chuzhi.x = -exitDir_chuzhi.x;
        exitDir_chuzhi.y = -exitDir_chuzhi.y;
    }

    dis = yv_s;
    Vector3d first_100_s;
    Vector3d first_100_e;
    first_100_s[0] = hz_x + exitDir.x * dis;
    first_100_s[1] = hz_y + exitDir.y * dis;
    vector<Vector3d> first_100;
    first_100.push_back(first_100_s);
    first_100_e[0] = first_100_s[0] - exitDir_chuzhi.x * 3.6;
    first_100_e[1] = first_100_s[1] - exitDir_chuzhi.y * 3.6;
    first_100.push_back(first_100_e);
    lines_100m_vertical_op.push_back(first_100);
    s_100_n++;
    m_100_dis += yv_s;
    if (s_100_n == 10)
    {
        int k = 0;
        if (int(m_100_dis / 1000) < m_100_dis / 1000)
            k = int(m_100_dis / 1000) + 1;
        else
            k = int(m_100_dis / 1000);

        lines_100m_vertical_stakeID_op.push_back("K" + to_string(k));
        s_100_n = 0;
    }
    else
    {
        lines_100m_vertical_stakeID_op.push_back(to_string(s_100_n));
    }

    double L1 = 0;
    L1 = sqrt((hz_x - lines_points[lines_number - 1][1][0]) * (hz_x - lines_points[lines_number - 1][1][0]) + (hz_y - lines_points[lines_number - 1][1][1]) * (hz_y - lines_points[lines_number - 1][1][1]));

    while (1)
    {
        dis = dis + 100;
        if (dis > L1)
            break;
        Vector3d p100_s;
        Vector3d p100_e;
        p100_s[0] = first_100_s[0] + exitDir.x * 100;
        p100_s[1] = first_100_s[1] + exitDir.y * 100;
        vector<Vector3d> p100;
        p100.push_back(p100_s);

        p100_e[0] = p100_s[0] - exitDir_chuzhi.x * 3.6;
        p100_e[1] = p100_s[1] - exitDir_chuzhi.y * 3.6;
        p100.push_back(p100_e);
        lines_100m_vertical_op.push_back(p100);
        s_100_n++;
        m_100_dis += 100;
        if (s_100_n == 10)
        {
            int k = 0;
            if (int(m_100_dis / 1000) < m_100_dis / 1000)
                k = int(m_100_dis / 1000) + 1;
            else
                k = int(m_100_dis / 1000);

            lines_100m_vertical_stakeID_op.push_back("K" + to_string(k));
            s_100_n = 0;
        }
        else
        {
            lines_100m_vertical_stakeID_op.push_back(to_string(s_100_n));
        }
        first_100_s[0] = p100_s[0];
        first_100_s[1] = p100_s[1];
    }


    Point1 PE1(lines_points[lines_number - 1][0][0], lines_points[lines_number - 1][0][1]);      
    Point1 PE2(lines_points[lines_number - 1][1][0], lines_points[lines_number - 1][1][1]);    

    alignmentElement  line_ex;
    line_ex.name = "line";
    line_ex.startPt = PE1;
    line_ex.endPt = PE2;
    line_ex.R = 0;
    line_ex.length = distance(PE1, PE2);
    vec_alignmentElements.push_back(line_ex);

    Point1 eXDir = { (PE2.x - PE1.x) / distance(PE1,PE2), (PE2.y - PE1.y) / distance(PE1,PE2) };//前切线方向单位向量
    Point1 eXDir_chuzhi;
    eXDir_chuzhi.x = -eXDir.y;
    eXDir_chuzhi.y = eXDir.x;
    Vector3d ET;
    Vector3d ET_e;
    ET[0] = lines_points[lines_number - 1][1][0];
    ET[1] = lines_points[lines_number - 1][1][1];
    vector<Vector3d> ET_;
    ET_.push_back(ET);

    if ((eXDir.x * eXDir_chuzhi.y - eXDir_chuzhi.x * eXDir.y) > 0)//标注向线路右边延申
    {
        eXDir_chuzhi.y = -eXDir_chuzhi.y;
        eXDir_chuzhi.x = -eXDir_chuzhi.x;
    }

    ET_e[0] = ET[0] - eXDir_chuzhi.x * 62;
    ET_e[1] = ET[1] - eXDir_chuzhi.y * 62;
    ET_.push_back(ET_e);
    lines_100m_vertical_op.push_back(ET_);
    lines_100m_vertical_stakeID_op.push_back("ZD K" + to_string(int(roads_length/1000)) + "+" + QString::number(fmod(roads_length, 1000), 'f', 4).toStdString());


    if (optimization_flag == 1)
    {
        for (int i = 0; i < label_vec_JD.size(); i++)
        {
            label_vec_JD[i].label->show();
        }

        for (int i = 0; i < label_vec_biazhu.size(); i++)
        {
            for (int j = 0; j < label_vec_biazhu[i].size(); j++)
            {
                label_vec_biazhu[i][j].label->show();
            }
        }
    }

    ofstream out_txt_file2;
    out_txt_file2.open("segment_pts_cur.txt", ios::out | ios::trunc);
    for (int i = 0; i + 1 < segment_pts_cur.size(); i++)
    {
        if (abs(segment_pts_cur[i][1]) < 0.00035)
            segment_pts_cur[i][1] = 0;
        if (abs(segment_pts_cur[i + 1][1]) < 0.00035)
            segment_pts_cur[i + 1][1] = 0;
        if (segment_pts_cur[i][1] != 0 && segment_pts_cur[i + 1][1] != 0)
        {
            Vector3d n1, n2;
            n1[0] = mycloud->cloud->points[segment_pts_cur[i + 1][0]].x -
                mycloud->cloud->points[segment_pts_cur[i][0]].x;
            n1[1] = mycloud->cloud->points[segment_pts_cur[i + 1][0]].y -
                mycloud->cloud->points[segment_pts_cur[i][0]].y;
            int mid = (segment_pts_cur[i][0] + segment_pts_cur[i + 1][0]) / 2;
            n2[0] = mycloud->cloud->points[mid].x -
                mycloud->cloud->points[segment_pts_cur[i][0]].x;
            n2[1] = mycloud->cloud->points[mid].y -
                mycloud->cloud->points[segment_pts_cur[i][0]].y;

            if ((n1[0] * n2[1] - n1[1] * n2[0]) < 0)
            {
                segment_pts_cur[i][1] = -(segment_pts_cur[i][1] + segment_pts_cur[i + 1][1]) / 2;
                segment_pts_cur[i + 1][1] = segment_pts_cur[i][1];
            }
            else
            {
                segment_pts_cur[i][1] = (segment_pts_cur[i][1] + segment_pts_cur[i + 1][1]) / 2;
                segment_pts_cur[i + 1][1] = segment_pts_cur[i][1];
            }
        }

        out_txt_file2
            << setiosflags(ios::fixed) << setprecision(4) << segment_pts_cur[i][0] << " "
            << setiosflags(ios::fixed) << setprecision(4) << segment_pts_cur[i][1] * 100000 << " "
            << endl;
    }

    int segment_pts_cur_size = segment_pts_cur.size();

    if (abs(segment_pts_cur[segment_pts_cur_size - 1][1]) < 0.00035)
        segment_pts_cur[segment_pts_cur_size - 1][1] = 0;
    out_txt_file2
        << setiosflags(ios::fixed) << setprecision(4) << segment_pts_cur[segment_pts_cur_size - 1][0] << " "
        << setiosflags(ios::fixed) << setprecision(4) << segment_pts_cur[segment_pts_cur_size - 1][1] * 100000 << " "
        << endl;
    out_txt_file2.close();


    if (optimization_flag == 1)
    {
        for (int i = 0; i < lines_intersections_vertical_op.size(); i++)//绘制五大桩及标注
        {
            int seg_pts_num = points_segments[i].size();
            Vector3d start_end_mid = (points_segments[i][seg_pts_num - 1] - points_segments[i][seg_pts_num - 2]);//前段直线段终点与后段直线段起点的中点

            Vector3d normal_bef_vertical;//前一直线段垂直向量
            normal_bef_vertical[0] = -start_end_mid[1] / (start_end_mid[0] * start_end_mid[0] + start_end_mid[1] * start_end_mid[1]);
            normal_bef_vertical[1] = start_end_mid[0] / (start_end_mid[0] * start_end_mid[0] + start_end_mid[1] * start_end_mid[1]);
            if ((normal_bef_vertical[0] * start_end_mid[1] - normal_bef_vertical[1] * start_end_mid[0]) > 0)
                normal_bef_vertical = -normal_bef_vertical;

            pcl::PointCloud<pcl::PointXYZ>::Ptr normal_bef_vertical_line(new pcl::PointCloud<pcl::PointXYZ>);
            startPt.x = points_segments[i][seg_pts_num - 1][0];
            startPt.y = points_segments[i][seg_pts_num - 1][1];
            startPt.z = 0;
            lines_intersection_vertical.clear();
            lines_intersection_vertical.push_back(points_segments[i][seg_pts_num - 1]);
            endPt.x = points_segments[i][seg_pts_num - 1][0] + normal_bef_vertical[0] * 20;
            endPt.y = points_segments[i][seg_pts_num - 1][1] + normal_bef_vertical[1] * 20;
            endPt.z = 0;
            Vector3d endpt;//后面还会用到
            endpt[0] = endPt.x;
            endpt[1] = endPt.y;
            endpt[2] = 0;
            lines_intersection_vertical.push_back(endpt);
            lines_intersections_vertical.push_back(lines_intersection_vertical);


            startPt.x = lines_intersections_vertical_op[i][0][0];//用优化点替代原始点
            startPt.y = lines_intersections_vertical_op[i][0][1];
            endPt.x = lines_intersections_vertical_op[i][1][0];
            endPt.y = lines_intersections_vertical_op[i][1][1];
            normal_bef_vertical_line->push_back(startPt);
            normal_bef_vertical_line->push_back(endPt);
            renderWidget_->addLines(normal_bef_vertical_line, "normal_bef_vertical_line" + QString::number(i), 255, 255, 255, 1);

            label_points la_po;
            la_po.point_3D.x() = (startPt.x + endPt.x) / 2;
            la_po.point_3D.y() = (startPt.y + endPt.y) / 2;
            la_po.point_3D.z() = (startPt.z + endPt.z) / 2;


            la_po.label_text = QString::fromStdString(lines_intersections_vertical_stakeID_op[i]);
            /*if (railwayAlignmentsName[i] == "line" && railwayAlignmentsName[i + 1] == "spiral")
                la_po.label_text = QString::fromStdString("ZH K" + to_string(int(K_Dis[i][1][0])) + " + " + to_string(K_Dis[i][1][1]));
            if (railwayAlignmentsName[i] == "spiral" && railwayAlignmentsName[i + 1] == "arc")
                la_po.label_text = QString::fromStdString("HY K" + to_string(int(K_Dis[i][1][0])) + " + " + to_string(K_Dis[i][1][1]));
            if (railwayAlignmentsName[i] == "arc" && railwayAlignmentsName[i + 1] == "spiral")
                la_po.label_text = QString::fromStdString("YH K" + to_string(int(K_Dis[i][1][0])) + " + " + to_string(K_Dis[i][1][1]));
            if (railwayAlignmentsName[i] == "spiral" && railwayAlignmentsName[i + 1] == "line")
                la_po.label_text = QString::fromStdString("HZ K" + to_string(int(K_Dis[i][1][0])) + " + " + to_string(K_Dis[i][1][1]));*/

            Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(la_po.point_3D);

            /* RotatedLabel* label = new RotatedLabel(this->renderWidget_);
             label->setAttribute(Qt::WA_TranslucentBackground, true);
             label->setText(la_po.label_text);
             label->setGeometry(label_Pos.x() - 1, label_Pos.y() + 1, 150, 30);

             label->setRotationAngle(45);

             QFont font("Arial", 10);
             label->setFont(font);

             label->setRotationAngle(45);*/

             // 创建 Label
            RotatedLabel* label = new RotatedLabel(this->renderWidget_);
            label->setAttribute(Qt::WA_TranslucentBackground, true);
            label->setAttribute(Qt::WA_NoSystemBackground);
            label->setStyleSheet("background: transparent; color: white;");

            // 设置文本和字体
            label->setText(la_po.label_text);
            QFont font("Arial", 10);
            label->setFont(font);

            // 旋转并调整尺寸
            //label->setRotationAngle(90);
            //label->adjustSize(); // 自动应用 sizeHint()

            // 如果需要手动定位，用旋转后的尺寸
            label->setGeometry(label_Pos.x(), label_Pos.y(), label->width(), label->height());

            la_po.label = label;
            label_vec_lines_vertical.push_back(la_po);

            if (railwayAlignmentsName[i] == "line" && railwayAlignmentsName[i + 1] == "spiral")
                lines_intersections_vertical_stakeID.push_back("ZH K" + to_string(int(K_Dis[i][1][0])) + "+" + to_string(K_Dis[i][1][1]));
            if (railwayAlignmentsName[i] == "spiral" && railwayAlignmentsName[i + 1] == "arc")
                lines_intersections_vertical_stakeID.push_back("HY K" + to_string(int(K_Dis[i][1][0])) + "+" + to_string(K_Dis[i][1][1]));
            if (railwayAlignmentsName[i] == "arc" && railwayAlignmentsName[i + 1] == "spiral")
                lines_intersections_vertical_stakeID.push_back("YH K" + to_string(int(K_Dis[i][1][0])) + "+" + to_string(K_Dis[i][1][1]));
            if (railwayAlignmentsName[i] == "spiral" && railwayAlignmentsName[i + 1] == "line")
                lines_intersections_vertical_stakeID.push_back("HZ K" + to_string(int(K_Dis[i][1][0])) + "+" + to_string(K_Dis[i][1][1]));
        }


        for (int i = 0; i < label_vec_lines_vertical.size(); i++)//显示五大桩标注
        {
            label_vec_lines_vertical[i].label->show();
        }

        /********************************************************绘制百米桩***********************************************************/
        //double dis = 0;
        double sum_dis = 0;
        label_points label_;
        label_vec_100m.clear();
        int draw_flag = 0;
        /*for (int i = 0; i + 1 < mycloud->cloud->points.size(); i++)
        {
            pcl::PointXYZ cen, end;
            cen.x = mycloud->cloud->points[i].x;
            cen.y = mycloud->cloud->points[i].y;

            Vector3d nor, cen2end;
            nor[0] = mycloud->cloud->points[i + 1].x - cen.x;
            nor[1] = mycloud->cloud->points[i + 1].y - cen.y;
            nor[2] = 0;
            cen2end[0] = -nor[1];
            cen2end[1] = nor[0];
            cen2end[2] = 0;

            pcl::PointCloud<pcl::PointXYZ>::Ptr cen_end(new pcl::PointCloud<pcl::PointXYZ>);
            draw_flag = 0;

            if ((abs(fmod(stakeID_distance[i][0] * 1000 + stakeID_distance[i][1], 100)) < 0.000001) || (abs(fmod(stakeID_distance[i][0] * 1000 + stakeID_distance[i][1], 100) - 100) < 0.000001))
            {
                end.x = cen.x + 2 * cen2end[0] / sqrt(cen2end[0] * cen2end[0] + cen2end[1] * cen2end[1]);
                end.y = cen.y + 2 * cen2end[1] / sqrt(cen2end[0] * cen2end[0] + cen2end[1] * cen2end[1]);
                end.z = cen.z;
                draw_flag = 100;
            }
            if ((abs(fmod(stakeID_distance[i][0] * 1000 + stakeID_distance[i][1], 1000)) < 0.000001) || (abs(fmod(stakeID_distance[i][0] * 1000 + stakeID_distance[i][1], 1000) - 1000) < 0.000001))
            {
                end.x = cen.x + 20 * cen2end[0] / sqrt(cen2end[0] * cen2end[0] + cen2end[1] * cen2end[1]);
                end.y = cen.y + 20 * cen2end[1] / sqrt(cen2end[0] * cen2end[0] + cen2end[1] * cen2end[1]);
                end.z = cen.z;
                draw_flag = 1000;
            }

            if ((i == 0) || ((i + 2) == mycloud->cloud->points.size()))
            {
                end.x = cen.x + 20 * cen2end[0] / sqrt(cen2end[0] * cen2end[0] + cen2end[1] * cen2end[1]);
                end.y = cen.y + 20 * cen2end[1] / sqrt(cen2end[0] * cen2end[0] + cen2end[1] * cen2end[1]);
                end.z = cen.z;
                cen_end->push_back(cen);
                cen_end->push_back(end);
                renderWidget_->addLines(cen_end, "100" + QString::number(i), 255, 255, 255, 1);
            }
            Vector3f end1;
            end1[0] = end.x;
            end1[1] = end.y;
            end1[2] = end.z;
            Eigen::Vector2f label_Pos = this->renderWidget_->camera->convert_3dTo2d(end1);
            QLabel* label = new QLabel(this->renderWidget_);
            label->setAttribute(Qt::WA_TranslucentBackground, true);

            if ((i == 0) || ((i + 2) == mycloud->cloud->points.size()))
            {
                label->setText("K" + QString::number(stakeID_distance[i][0]) + "+" + QString::number(stakeID_distance[i][1], 'f', 3));
            }
            else
            {
                if (draw_flag == 100)
                    label->setText(QString::number(int(stakeID_distance[i][1] / 100)));
                if (draw_flag == 1000)
                    label->setText("K" + QString::number(stakeID_distance[i][0]));
            }

            if (((i != 0)))
                if (((i + 2) != mycloud->cloud->points.size()))
                    if (draw_flag == 0)
                        continue;

            if ((i != 0) && ((i + 2) != mycloud->cloud->points.size()))
            {

            }

            label->setGeometry(label_Pos.x(), label_Pos.y(), 150, 30);
            QFont font("Arial", 10);
            label->setFont(font);
            label_.label = label;
            label_.point_3D.x() = end.x;
            label_.point_3D.y() = end.y;
            label_.point_3D.z() = end.z;
            label_vec_100m.push_back(label_);
            dis = 0;
        }*/

        for (int i = 0; i < lines_100m_vertical_op.size(); i++)//绘制百米标标线
        {
            pcl::PointCloud<pcl::PointXYZ>::Ptr cen_end(new pcl::PointCloud<pcl::PointXYZ>);
            pcl::PointXYZ cen, end;
            cen.x = lines_100m_vertical_op[i][0][0];
            cen.y = lines_100m_vertical_op[i][0][1];
            end.x = lines_100m_vertical_op[i][1][0];
            end.y = lines_100m_vertical_op[i][1][1];
            cen_end->push_back(cen);
            cen_end->push_back(end);
            renderWidget_->addLines(cen_end, "100" + QString::number(i), 255, 255, 255, 1);

            Vector3f end_;
            end_[0] = (cen.x + end.x) / 2;
            end_[1] = (cen.y + end.y) / 2;
            end_[2] = 0;
            Eigen::Vector2f label_Pos = this->renderWidget_->camera->convert_3dTo2d(end_);
            RotatedLabel* label = new RotatedLabel(this->renderWidget_);
            label->setAttribute(Qt::WA_TranslucentBackground, true);
            label->setGeometry(label_Pos.x(), label_Pos.y(), 150, 30);
            label->setText(QString::fromStdString(lines_100m_vertical_stakeID_op[i]));
            QFont font("Arial", 10);
            label->setFont(font);

            //label->setRotationAngle(90);
            //label->adjustSize(); // 自动应用 sizeHint()

            label_.label = label;
            label_.point_3D.x() = end_[0];
            label_.point_3D.y() = end_[1];
            label_.point_3D.z() = end_[2];
            label_vec_100m.push_back(label_);
        }

        for (int i = 0; i < label_vec_100m.size(); i++)//绘制百米标标注
        {
            label_vec_100m[i].label->show();
        }
        /*********************************************************************************************************************************/

        vector<Vector3d> raw_points;
        for (int i = 0; i < dis_points.size(); i++)
        {
            Vector3d p1;
            p1[0] = dis_points[i][1] - int(dis_points[0][1]);
            p1[1] = dis_points[i][2] - int(dis_points[0][2]);
            p1[2] = 0;
            raw_points.push_back(p1);
        }

        ofstream engineering_out_rmse_txt_file1;
        engineering_out_rmse_txt_file1.open("engineering_output_rmse.txt", ios::out | ios::trunc);
        //使用不同颜色渲染直线-缓和曲线-圆曲线
        for (int i = 0; i < vec_alignmentElements.size(); i++)
        {
            MyCloudPtr newPcd;
            newPcd.reset(new MyCloud);
            QColor color_;

            ofstream out_rmse_txt_file1;
            out_rmse_txt_file1.open("engineering_output_coordinates" + to_string(i) + ".txt", ios::out | ios::trunc);

            if (vec_alignmentElements[i].name == "line")
            {
                color_ = Qt::blue;
                vector<Vector3d> points = line_sample(vec_alignmentElements[i].startPt, vec_alignmentElements[i].endPt, 0.01);

                Vector3d s_start, s_end;
                s_start[0] = vec_alignmentElements[i].startPt.x;
                s_start[1] = vec_alignmentElements[i].startPt.y;
                s_start[2] = 0;
                s_end[0] = vec_alignmentElements[i].endPt.x;
                s_end[1] = vec_alignmentElements[i].endPt.y;
                s_end[2] = 0;

                long start_pos = ccltNearestPointIndex(s_start, raw_points);
                long end_pos = ccltNearestPointIndex(s_end, raw_points);

                double dis = 0;
                for (int j = start_pos; j < end_pos; ++j)
                {
                    long pos = ccltNearestPointIndex(raw_points[j], points);
                    dis += ((raw_points[j][0] - points[pos][0]) * (raw_points[j][0] - points[pos][0]) + (raw_points[j][1] - points[pos][1]) * (raw_points[j][1] - points[pos][1]));
                }
                engineering_out_rmse_txt_file1 << setiosflags(ios::fixed) << setprecision(6) << sqrt(dis / (end_pos - start_pos + 0.00000000000000000000001)) << endl;


                for (int j = 0; j < points.size(); j++)
                {
                    PointT P;
                    P.x = points[j][0];
                    P.y = points[j][1];
                    P.z = points[j][2];
                    newPcd->cloud->points.push_back(P);

                    out_rmse_txt_file1
                        << setiosflags(ios::fixed) << setprecision(4) << P.x + double(int(dis_points[0][1])) << " "
                        << setiosflags(ios::fixed) << setprecision(4) << P.y + double(int(dis_points[0][2])) << " "
                        << setiosflags(ios::fixed) << setprecision(4) << P.z
                        << endl;

                }
            }
            if (vec_alignmentElements[i].name == "arc")
            {
                color_ = Qt::red;
                Point1 startPt = vec_alignmentElements[i].startPt;
                Point1 endPt = vec_alignmentElements[i].endPt;
                Point1 cen = vec_alignmentElements[i].center;
                double arc_length = vec_alignmentElements[i].length;
                double R = vec_alignmentElements[i].R;
                bool isCCW = vec_alignmentElements[i].isCCW;

                vector<Vector3d> points = arc_sample(startPt, endPt, cen, arc_length, R, isCCW, 0.01);

                Vector3d s_start, s_end;
                s_start[0] = vec_alignmentElements[i].startPt.x;
                s_start[1] = vec_alignmentElements[i].startPt.y;
                s_start[2] = 0;
                s_end[0] = vec_alignmentElements[i].endPt.x;
                s_end[1] = vec_alignmentElements[i].endPt.y;
                s_end[2] = 0;

                long start_pos = ccltNearestPointIndex(s_start, raw_points);
                long end_pos = ccltNearestPointIndex(s_end, raw_points);

                double dis = 0;
                for (int j = start_pos; j < end_pos; ++j)
                {
                    long pos = ccltNearestPointIndex(raw_points[j], points);
                    dis += ((raw_points[j][0] - points[pos][0]) * (raw_points[j][0] - points[pos][0]) + (raw_points[j][1] - points[pos][1]) * (raw_points[j][1] - points[pos][1]));
                }
                engineering_out_rmse_txt_file1 << setiosflags(ios::fixed) << setprecision(6) << sqrt(dis / (end_pos - start_pos + 0.00000000000000000000001)) << endl;

                for (int j = 0; j < points.size(); j++)
                {
                    PointT P;
                    P.x = points[j][0];
                    P.y = points[j][1];
                    P.z = points[j][2];
                    newPcd->cloud->points.push_back(P);

                    out_rmse_txt_file1
                        << setiosflags(ios::fixed) << setprecision(4) << P.x + double(int(dis_points[0][1])) << " "
                        << setiosflags(ios::fixed) << setprecision(4) << P.y + double(int(dis_points[0][2])) << " "
                        << setiosflags(ios::fixed) << setprecision(4) << P.z
                        << endl;

                }
            }
            if (vec_alignmentElements[i].name == "spiral")
            {
                vector<Vector3d> points;
                color_ = Qt::yellow;

                if (vec_alignmentElements[i + 1].name == "arc")
                {
                    Point1 startPt = vec_alignmentElements[i].startPt;
                    double lo1 = vec_alignmentElements[i].length;
                    double R1 = vec_alignmentElements[i + 1].R;
                    Point1  entryDir = vec_alignmentElements[i].entryDir;
                    bool dir_sign = vec_alignmentElements[i + 1].isCCW;
                    points = spiral_en_sample(startPt, lo1, R1, entryDir, dir_sign, 0.01);//入缓和曲线部分采样
                }
                else
                {
                    Point1 startPt = vec_alignmentElements[i].endPt;
                    double lo1 = vec_alignmentElements[i].length;
                    double R1 = vec_alignmentElements[i - 1].R;
                    Point1  entryDir = vec_alignmentElements[i].entryDir;
                    bool dir_sign = !vec_alignmentElements[i - 1].isCCW;
                    points = spiral_ex_sample(startPt, lo1, R1, entryDir, dir_sign, 0.01);//出缓和曲线部分采样
                }

                Vector3d s_start, s_end;
                s_start[0] = vec_alignmentElements[i].startPt.x;
                s_start[1] = vec_alignmentElements[i].startPt.y;
                s_start[2] = 0;
                s_end[0] = vec_alignmentElements[i].endPt.x;
                s_end[1] = vec_alignmentElements[i].endPt.y;
                s_end[2] = 0;

                long start_pos = ccltNearestPointIndex(s_start, raw_points);
                long end_pos = ccltNearestPointIndex(s_end, raw_points);

                double dis = 0;
                for (int j = start_pos; j < end_pos; ++j)
                {
                    long pos = ccltNearestPointIndex(raw_points[j], points);
                    dis += ((raw_points[j][0] - points[pos][0]) * (raw_points[j][0] - points[pos][0]) + (raw_points[j][1] - points[pos][1]) * (raw_points[j][1] - points[pos][1]));
                }

                engineering_out_rmse_txt_file1 << setiosflags(ios::fixed) << setprecision(6) << sqrt(dis / (end_pos - start_pos + 0.00000000000000000000001)) << endl;

                for (int j = 0; j < points.size(); j++)
                {
                    PointT P;
                    P.x = points[j][0];
                    P.y = points[j][1];
                    P.z = points[j][2];
                    newPcd->cloud->points.push_back(P);

                    out_rmse_txt_file1
                        << setiosflags(ios::fixed) << setprecision(4) << P.x + double(int(dis_points[0][1])) << " "
                        << setiosflags(ios::fixed) << setprecision(4) << P.y + double(int(dis_points[0][2])) << " "
                        << setiosflags(ios::fixed) << setprecision(4) << P.z
                        << endl;

                }
            }
            out_rmse_txt_file1.close();

            newPcd->toPointCloudGL();
            newPcd->setName("CenterPoints" + QString::number(i));

            Eigen::Vector4i singleColor(color_.red(), color_.green(), color_.blue(), 255);
            newPcd->setSingleColor(singleColor);
            newPcd->setAttributeMode(RENDER_COLOR_MODE::COLOR_FROM_SINGLE);
            renderWidget_->addPointCloud(newPcd);
        }

        engineering_out_rmse_txt_file1.close();
    }
}

void AlignmentOutput::readData()
{
    stakeID_distance_2.clear();
    MyCloud mycloud_c;
    MyCloud mycloud_raw;
    QString fileName = QFileDialog::getOpenFileName(
        this, tr("open"),         // 指定弹窗标题
        "./Data/",                        // 指定文件路径
        tr("*.txt"));                     // 指定读取的文件类型

    if (fileName.isEmpty()) return;
    std::string f = fileName.toStdString();
    ifstream inf;     //用ifstream类定义输入对象
    string line, s;
    inf.open(f);  //注意输出流要先打开文件！！！

    vector<Eigen::Vector3d> points_raw;

    while (getline(inf, line)) //获取一行内容
    {
        istringstream stream(line);
        vector<double> p;
        int i_num = 0;
        vector<double> vec;
        Vector3d centerPt;
        Vector3d stakeId;
        Vector3d dis_point;
        while (stream >> s)
        {
            i_num++;
            if (i_num == 1)
            {
                long double id = stod(s);
                stakeId[0] = int(id/1000);
                stakeId[1] = std::round(fmod(id, 1000));

                dis_point[0] = id;
            }
            if (i_num == 2)
            {
                long double id = stod(s);
                centerPt[0] = id;

                dis_point[1] = id;
            }
            if (i_num == 3)
            {
                long double id = stod(s);
                centerPt[1] = id;

                dis_point[2] = id;
            }
            centerPt[2] = 0;
        }
        stakeID_distance_2.push_back(stakeId);
        dis_points.push_back(dis_point);
        points_raw.push_back(centerPt);
    }
    inf.close();

    pcl::PointCloud<pcl::PointXYZ>::Ptr left_train_pcd_(new pcl::PointCloud<pcl::PointXYZ>);
    for (int i = 0; i < points_raw.size(); i++)
    {
        pcl::PointXYZRGBA p1;
        pcl::PointXYZ p;
        p.x = points_raw[i][0] - int(points_raw[0][0]);
        p.y = points_raw[i][1] - int(points_raw[0][1]);
        p.z = points_raw[i][2];
        p1.x = points_raw[i][0] - int(points_raw[0][0]);
        p1.y = points_raw[i][1] - int(points_raw[0][1]);
        p1.z = points_raw[i][2];

        left_train_pcd_->push_back(p);
        mycloud_raw.cloud->points.push_back(p1);
    }

    insertLinePoints(*left_train_pcd_, 1);//插值成1m一个的点

    vector<Eigen::Vector3d> points_raw_jiami;

    for (int i = 0; i < left_train_pcd_->points.size(); i++)
    {
        Eigen::Vector3d p;
        p[0] = left_train_pcd_->points[i].x;
        p[1] = left_train_pcd_->points[i].y;
        p[2] = left_train_pcd_->points[i].z;
        points_raw_jiami.push_back(p);
    }

    int points_raw_jiami_n = points_raw_jiami.size();
    int points_raw_n = points_raw.size();
    if (points_raw_jiami[points_raw_jiami_n - 1][0] != points_raw[points_raw_n - 1][0] &&
        points_raw_jiami[points_raw_jiami_n - 1][1] != points_raw[points_raw_n - 1][1])
    {
        Eigen::Vector3d p;
        p[0]= points_raw[points_raw_n - 1][0]- int(points_raw[0][0]);
        p[1] = points_raw[points_raw_n - 1][1] - int(points_raw[0][1]);
        points_raw_jiami.push_back(p);
    }

    for (int i = 0; i < points_raw_jiami.size(); i++)//xyz均需去中心化
    {
        pcl::PointXYZRGBA p;
        p.x = points_raw_jiami[i][0];
        p.y = points_raw_jiami[i][1];
        p.z = points_raw_jiami[i][2];
        mycloud_c.cloud->points.push_back(p);
    }

    MyCloudPtr cloud = std::make_shared<MyCloud>();
    cloud->fileBaseName = mycloud_c.fileBaseName;
    cloud->cloud = mycloud_c.cloud;
    cloud->offset.x() = double(int(points_raw[0][0]));
    cloud->offset.y() = double(int(points_raw[0][1]));
    cloud->toPointCloudGL();

    this->mycloud = cloud;
    this->stakeID_distance_2 = stakeID_distance_2;
    this->stakeID_distance = stakeID_distance_2;

    MyCloudPtr cloud_raw = std::make_shared<MyCloud>();
    cloud_raw->fileBaseName = mycloud_raw.fileBaseName;
    cloud_raw->cloud = mycloud_raw.cloud;
    cloud_raw->offset.x() = double(int(points_raw[0][0]));
    cloud_raw->offset.y() = double(int(points_raw[0][1]));
    cloud_raw->toPointCloudGL();

    connect(renderWidget_->toolCamera.get(), &ToolCamera::posChanged, this, &AlignmentOutput::update_label_pos, Qt::UniqueConnection);
    QColor color_ = Qt::red;
    Eigen::Vector4i singleColor(color_.red(), color_.green(), color_.blue(), 255);
    cloud_raw->setSingleColor(singleColor);
    cloud_raw->setAttributeMode(RENDER_COLOR_MODE::COLOR_FROM_SINGLE);
    renderWidget_->addPointCloud(cloud_raw);

    for (int i = 0; i < pointsID_biaozhu.size(); i++)
    {
        pointsID_biaozhu[i].label->hide();
    }
    pointsID_biaozhu.clear();

    for (int i=0;i< points_raw.size();i++)
    {
        label_points la_po;
        la_po.point_3D.x() = points_raw[i][0]- int(points_raw[0][0]);
        la_po.point_3D.y() = points_raw[i][1]- int(points_raw[0][1]);
        la_po.point_3D.z() = points_raw[i][2];
        la_po.label_text = QString::number(int(stakeID_distance_2[i][0] * 1000 + stakeID_distance_2[i][1]));
        Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(la_po.point_3D);
        QLabel* label = new QLabel(this->renderWidget_);
        label->setAttribute(Qt::WA_TranslucentBackground, true);
        label->setText(la_po.label_text);
        label->setGeometry(label_Pos.x() - 1, label_Pos.y() + 1, 150, 30);
        QFont font("Arial", 10);
        label->setFont(font);
        la_po.label = label;
        pointsID_biaozhu.push_back(la_po);
    }
    
    insertLinePoints(*left_train_pcd_, 0.01);//插值成1cm一个的点

    ofstream out_txt_file_1;
    out_txt_file_1.open("center_jiami.txt");
    for (int i = 0; i < left_train_pcd_->points.size(); i++)
    {
        out_txt_file_1
            << setiosflags(ios::fixed) << setprecision(4) << left_train_pcd_->points[i].x + double(int(points_raw[0][0])) << " "
            << setiosflags(ios::fixed) << setprecision(4) << left_train_pcd_->points[i].y + double(int(points_raw[0][1])) << " "
            << endl;
    }
    out_txt_file_1.close();

    /*for (int i = 0; i < pointsID_biaozhu.size(); i++)
    {
        pointsID_biaozhu[i].label->show();
    }*/
}

void AlignmentOutput::startFitting()
{
    //std::ofstream outFile("output.csv");

    //std::string f = "para.txt";
    //ifstream inf;     //用ifstream类定义输入对象
    //string line, s;
    //inf.open(f);  //注意输出流要先打开文件！！！

    //vector<Eigen::Vector3d> points_raw;

    //while (getline(inf, line)) //获取一行内容
    //{
    //    istringstream stream(line);
    //    while (stream >> s)
    //    {
    //        cout << s << ",";
    //        if (s == "NULL")
    //            outFile << "" <<",";
    //        else
    //            outFile << s << ",";
    //    }
    //    outFile << "\n";
    //    cout << endl;
    //}
    //inf.close();
    //outFile.close();
    //std::cout << "CSV 文件已生成: output.csv" << std::endl;

    showDiff = nullptr;//原始点与优化点偏差窗口
    showRailwayAlignmentsParDialog = nullptr;//铁路线形参数窗口

    railwayThread = nullptr;//原始点与优化点偏差窗口
    ReRailwayThread = nullptr;//铁路线形参数窗口
    dlg = nullptr;
    railwayThread = new A_railwayAlignmentsParExtractProgress(this);
    ReRailwayThread = new A_ReRailwayAlignmentsParExtractProgress(this);
    dlg = new WidgetProgress(this);

    connect(railwayThread, &A_railwayAlignmentsParExtractProgress::progress, this, &AlignmentOutput::updateRailwayAlignmentsExtractProgress);

    connect(renderWidget_->toolCamera.get(), &ToolCamera::posChanged, this, &AlignmentOutput::update_label_pos, Qt::UniqueConnection);
    renderWidget_->removeAllShapes();//删除所有矢量标注

    vector<Vector3d> centerPoints_;
    vector<Vector3d> centerPoints_2;
    for (int i = 0; i < mycloud->cloud->points.size(); i++)
    {
        Vector3d p;
        p[0] = mycloud->cloud->points[i].x;
        p[1] = mycloud->cloud->points[i].y;
        p[2] = mycloud->cloud->points[i].z;
        centerPoints_.push_back(p);
    }
    emit emitTrainPoints1(centerPoints_, centerPoints_2);
    WidgetProgress dlg(this);
    dlg.set_timeBuff(200);
    dlg.set_work(railwayThread);
    dlg.exec();
    //以上为线形参数初值拟合
    //connect(showRailwayAlignmentsParDialog, &railwayAlignmentsParDialog::segmentsEndPointsIndex, this, &AlignmentOutput::recalculatePara1);

    optimization_flag = 1;

    alignmentParaShow();

    calcuateDiff();

    //alignmentParaOptimization();//线形参数优化

    //selectedPolygon.clear();
    //vec_alignmentElements.clear();

    //lines_intersections_vertical_stakeID.clear();//存储标注里程处的里程text,用于界面显示
    //lines_intersections_vertical_stakeID_op.clear();//存储标注里程处的里程text,用于dxf保存
    //lines_100m_vertical_stakeID_op.clear();//存储标注里程处的里程text,用于dxf保存

    //lines_intersections.clear();//保存交线端点，用于绘制dxf
    //lines_intersections_op.clear();//保存交线端点，用于绘制dxf

    //lines_intersections_vertical.clear();//保存直线端点垂直标线端点，用于绘制dxf
    //lines_intersections_vertical_op.clear();//保存直线端点垂直标线端点，用于绘制dxf
    //lines_100m_vertical_op.clear();//保存直线端点垂直标线端点，用于绘制dxf

    //tedaqiaochaqi_points.clear();//保存特大桥插旗点
    //chaqiPara_vec.clear();//插旗参数

    //label_vec.clear();//存储添加属性的label
    //label_vec_lines_vertical.clear();//存储ZH HY YH HZ里程标签label
    //label_vec_100m.clear();//存储百米桩里程标签label
    //label_vec_JD.clear();//存储直线段交点标签label
    //label_vec_biazhu.clear();//存储直线段交点标注标签label
    //pointsID_biaozhu.clear();//点号标注
    //op_points.clear();//优化后的点要更新

    //alignmentParaShow();

    //calcuateDiff();

    showDiff = new railwayAlignmentsParDialog("diff.txt");
    showDiff->show();

    showRailwayAlignmentsParDialog = new railwayAlignmentsParDialog("out_txt_file_alignmets_utf8.txt");
    showRailwayAlignmentsParDialog->show();

    connect(showRailwayAlignmentsParDialog, &railwayAlignmentsParDialog::emitR1, this, &AlignmentOutput::recalculatePara2);
    connect(showDiff, &railwayAlignmentsParDialog::deletePointsIndex, this, &AlignmentOutput::recalculatePara_fitting);

    drawRawDataPoints();//绘制原始点位
}

void AlignmentOutput::recalculatePara1(vector<vector<Vector3d>> segmentsEndPointsIndex)//修改线形几何单元端点桩号后，重新计算几何单元参数
{
    //std::cout << "nihao" << endl;
}

void AlignmentOutput::recalculatePara2(std::vector<double> vecR,std::vector<double> lo_before, std::vector<double> lo_after)//修改线形几何单元端点桩号后，重新计算几何单元参数
{
    for (int i = 0; i < pointsID_biaozhu.size(); i++)
    {
        pointsID_biaozhu[i].label->hide();
    }
    for (int i = 0; i < label_vec_lines_vertical.size(); i++)
    {
        label_vec_lines_vertical[i].label->hide();
    }
    for (int i = 0; i < label_vec.size(); i++)
    {
        label_vec[i].label->hide();
    }
    for (int i = 0; i < label_vec_100m.size(); i++)
    {
        label_vec_100m[i].label->hide();
    }
    for (int i = 0; i < label_vec_JD.size(); i++)
    {
        label_vec_JD[i].label->hide();
    }
    for (int i = 0; i < label_vec_biazhu.size(); i++)
    {
        for (int j = 0; j < label_vec_biazhu[i].size(); j++)
        {
            label_vec_biazhu[i][j].label->hide();
        }
    }

    renderWidget_->removeAllShapes();//删除所有矢量标注

    selectedPolygon.clear();
    vec_alignmentElements.clear();
    
    //K_Dis.clear();//存储各段线形的起始桩号
    //railwayAlignmentsName.clear();//中心线点链分割后的线形名称
    //points_segments.clear();//分段点
    //lines_coefficients.clear();//保存ransac拟合直线方程参数
    //lines_points.clear();//保存分割的直线段端点
    //lines_points_stakeID.clear();//保存分割的直线段端点里程
    lines_intersections_vertical_stakeID.clear();//存储标注里程处的里程text,用于界面显示
    lines_intersections_vertical_stakeID_op.clear();//存储标注里程处的里程text,用于dxf保存
    lines_100m_vertical_stakeID_op.clear();//存储标注里程处的里程text,用于dxf保存

    //三个图层 1分割后的中心点2直线端点与交点连线3分割点处标注

    lines_intersections.clear();//保存交线端点，用于绘制dxf
    lines_intersections_op.clear();//保存交线端点，用于绘制dxf

    lines_intersections_vertical.clear();//保存直线端点垂直标线端点，用于绘制dxf
    lines_intersections_vertical_op.clear();//保存直线端点垂直标线端点，用于绘制dxf
    lines_100m_vertical_op.clear();//保存直线端点垂直标线端点，用于绘制dxf

    tedaqiaochaqi_points.clear();//保存特大桥插旗点
    chaqiPara_vec.clear();//插旗参数

    //cur.clear();//保存每个点的曲率
    //segment_pts_cur.clear();//保存线形分段点曲率
    /* trainStation_* m_trainStation;*/
    //arc_alignments.clear();
    //alignments_name_length_vec.clear();//记录曲线名称及长度
    for (int i = 0; i < vecR.size(); i++)//根据曲线参数表更新曲线参数
    {
        arc_alignments[i] = vecR[i];
        alignments_name_length_vec[i * 4 + 1].length = lo_before[i];//前缓和曲线长
        alignments_name_length_vec[i * 4 + 3].length = lo_after[i];//后缓和曲线长
    }

    label_vec.clear();//存储添加属性的label
    label_vec_lines_vertical.clear();//存储ZH HY YH HZ里程标签label
    label_vec_100m.clear();//存储百米桩里程标签label
    label_vec_JD.clear();//存储直线段交点标签label
    label_vec_biazhu.clear();//存储直线段交点标注标签label
    pointsID_biaozhu.clear();//点号标注
    op_points.clear();//优化后的点要更新

    /*用更新后的表格中的里程和坐标替换原始读入数据*/
    //stakeID_distance_2.clear();
    //dis_points.clear();//用于计算拟合点与原始点偏差

    //MyCloud mycloud_c;
    //MyCloud mycloud_raw;
    //vector<Eigen::Vector3d> points_raw;
    //pcl::PointCloud<pcl::PointXYZ>::Ptr left_train_pcd_(new pcl::PointCloud<pcl::PointXYZ>);
    //for (int i = 0; i < points_raw.size(); i++)
    //{
    //    pcl::PointXYZRGBA p1;
    //    pcl::PointXYZ p;
    //    p.x = points_raw[i][0] - int(points_raw[0][0]);
    //    p.y = points_raw[i][1] - int(points_raw[0][1]);
    //    p.z = points_raw[i][2];
    //    p1.x = points_raw[i][0] - int(points_raw[0][0]);
    //    p1.y = points_raw[i][1] - int(points_raw[0][1]);
    //    p1.z = points_raw[i][2];

    //    left_train_pcd_->push_back(p);
    //    mycloud_raw.cloud->points.push_back(p1);
    //}

    //insertLinePoints(*left_train_pcd_, 1);//插值成1m一个的点

    //vector<Eigen::Vector3d> points_raw_jiami;

    //for (int i = 0; i < left_train_pcd_->points.size(); i++)
    //{
    //    Eigen::Vector3d p;
    //    p[0] = left_train_pcd_->points[i].x;
    //    p[1] = left_train_pcd_->points[i].y;
    //    p[2] = left_train_pcd_->points[i].z;
    //    points_raw_jiami.push_back(p);
    //}

    //int points_raw_jiami_n = points_raw_jiami.size();
    //int points_raw_n = points_raw.size();
    //if (points_raw_jiami[points_raw_jiami_n - 1][0] != points_raw[points_raw_n - 1][0] &&
    //    points_raw_jiami[points_raw_jiami_n - 1][1] != points_raw[points_raw_n - 1][1])
    //{
    //    Eigen::Vector3d p;
    //    p[0] = points_raw[points_raw_n - 1][0] - int(points_raw[0][0]);
    //    p[1] = points_raw[points_raw_n - 1][1] - int(points_raw[0][1]);
    //    points_raw_jiami.push_back(p);
    //}

    //for (int i = 0; i < points_raw_jiami.size(); i++)//xyz均需去中心化
    //{
    //    pcl::PointXYZRGBA p;
    //    p.x = points_raw_jiami[i][0];
    //    p.y = points_raw_jiami[i][1];
    //    p.z = points_raw_jiami[i][2];
    //    mycloud_c.cloud->points.push_back(p);
    //}

    //MyCloudPtr cloud = std::make_shared<MyCloud>();
    //cloud->fileBaseName = mycloud_c.fileBaseName;
    //cloud->cloud = mycloud_c.cloud;
    //cloud->offset.x() = double(int(points_raw[0][0]));
    //cloud->offset.y() = double(int(points_raw[0][1]));
    //cloud->toPointCloudGL();

    //stakeID_distance_2 = stakeID_dis;
    //for (int i = 0; i < stakeID_distance_2.size(); i++)
    //{
    //    Vector3d dis_point;
    //    dis_point[0] = stakeID_distance_2[i][0] * 1000 + stakeID_distance_2[i][1];
    //    dis_point[1] = points_raw[i][0];
    //    dis_point[2] = points_raw[i][1];
    //    dis_points.push_back(dis_point);
    //}

    //this->mycloud = cloud;
    //this->stakeID_distance_2 = stakeID_distance_2;
    //this->stakeID_distance = stakeID_distance_2;



    /**重新计算不再需要拟合，只需要从列表中获取半径和缓和曲线长即可**/
    //vector<Vector3d> centerPoints_;
    //for (int i = 0; i < mycloud->cloud->points.size(); i++)
    //{
    //    Vector3d p;
    //    p[0] = mycloud->cloud->points[i].x;
    //    p[1] = mycloud->cloud->points[i].y;
    //    p[2] = mycloud->cloud->points[i].z;
    //    centerPoints_.push_back(p);
    //}

    //emit emitTrainPoints1(centerPoints_, centerPoints_);
    //emit stakeID_distance_(stakeID_distance_2);
   
    //emit emitVecR(vecR);
    //bool reStartWork = true;
    //emit emitReStartWork(reStartWork);
    ////emit segmentsEndPointsIndex_(segmentsEndPointsIndex);
    //WidgetProgress dlg(this);
    //dlg.set_timeBuff(120);
    //dlg.set_work(ReRailwayThread);
    //dlg.exec();

    alignmentParaShow();
    calcuateDiff();

    showDiff->close();
    showDiff->deleteLater(); // 安全删除
    showDiff = nullptr;
    showDiff = new railwayAlignmentsParDialog("diff.txt");
    showDiff->show();

    showRailwayAlignmentsParDialog->close();
    showRailwayAlignmentsParDialog->deleteLater(); // 安全删除
    showRailwayAlignmentsParDialog= nullptr;
    showRailwayAlignmentsParDialog = new railwayAlignmentsParDialog("out_txt_file_alignmets_utf8.txt");
    showRailwayAlignmentsParDialog->show();

    drawRawDataPoints();//绘制原始点位
    connect(showRailwayAlignmentsParDialog, &railwayAlignmentsParDialog::emitR1, this, &AlignmentOutput::recalculatePara2);
    connect(showDiff, &railwayAlignmentsParDialog::deletePointsIndex, this, &AlignmentOutput::recalculatePara_fitting);
}

void AlignmentOutput::recalculatePara_fitting(std::vector<int> delete_id)//修改线形几何单元端点桩号后，重新计算几何单元参数
{
    renderWidget_->removeAllShapes();
    renderWidget_->removeAllPointClouds();

    showDiff->hide();
    showRailwayAlignmentsParDialog->hide();

    for (int i = 0; i < pointsID_biaozhu.size(); i++)
    {
        pointsID_biaozhu[i].label->hide();
    }
    for (int i = 0; i < label_vec_lines_vertical.size(); i++)
    {
        label_vec_lines_vertical[i].label->hide();
    }
    for (int i = 0; i < label_vec.size(); i++)
    {
        label_vec[i].label->hide();
    }
    for (int i = 0; i < label_vec_100m.size(); i++)
    {
        label_vec_100m[i].label->hide();
    }
    for (int i = 0; i < label_vec_JD.size(); i++)
    {
        label_vec_JD[i].label->hide();
    }
    for (int i = 0; i < label_vec_biazhu.size(); i++)
    {
        for (int j = 0; j < label_vec_biazhu[i].size(); j++)
        {
            label_vec_biazhu[i][j].label->hide();
        }
    }

    renderWidget_->removeAllPointClouds();//删除所有点云
    renderWidget_->removeAllShapes();//删除所有矢量标注
    selectedPolygon.clear();
    vec_alignmentElements.clear();

    K_Dis.clear();//存储各段线形的起始桩号
    railwayAlignmentsName.clear();//中心线点链分割后的线形名称
    points_segments.clear();//分段点
    lines_coefficients.clear();//保存ransac拟合直线方程参数
    lines_points.clear();//保存分割的直线段端点
    lines_points_stakeID.clear();//保存分割的直线段端点里程
    lines_intersections_vertical_stakeID.clear();//存储标注里程处的里程text,用于界面显示
    lines_intersections_vertical_stakeID_op.clear();//存储标注里程处的里程text,用于dxf保存
    lines_100m_vertical_stakeID_op.clear();//存储标注里程处的里程text,用于dxf保存

    //三个图层 1分割后的中心点2直线端点与交点连线3分割点处标注

    lines_intersections.clear();//保存交线端点，用于绘制dxf
    lines_intersections_op.clear();//保存交线端点，用于绘制dxf

    lines_intersections_vertical.clear();//保存直线端点垂直标线端点，用于绘制dxf
    lines_intersections_vertical_op.clear();//保存直线端点垂直标线端点，用于绘制dxf
    lines_100m_vertical_op.clear();//保存直线端点垂直标线端点，用于绘制dxf

    tedaqiaochaqi_points.clear();//保存特大桥插旗点
    chaqiPara_vec.clear();//插旗参数

    cur.clear();//保存每个点的曲率
    segment_pts_cur.clear();//保存线形分段点曲率
    arc_alignments.clear();
    alignments_name_length_vec.clear();//记录曲线名称及长度
   
    label_vec.clear();//存储添加属性的label
    label_vec_lines_vertical.clear();//存储ZH HY YH HZ里程标签label
    label_vec_100m.clear();//存储百米桩里程标签label
    label_vec_JD.clear();//存储直线段交点标签label
    label_vec_biazhu.clear();//存储直线段交点标注标签label
    pointsID_biaozhu.clear();//点号标注
    op_points.clear();//优化后的点要更新

    stakeID_distance_2.clear();
    //dis_points.clear();//用于计算拟合点与原始点偏差

    //清空所有全局变量后，将原始点云按照传入的删除点位索引进行删减，重新进行拟合计算
    std::sort(delete_id.begin(), delete_id.end(), greater<int>());//将元素按照从大到小排序
    for (int i = 0; i < delete_id.size(); i++)
    {
        dis_points.erase(dis_points.begin() + delete_id[i]);
    }

    MyCloud mycloud_c;
    MyCloud mycloud_raw;
    vector<Eigen::Vector3d> points_raw;
    for (int i = 0; i < dis_points.size(); i++)
    {
        Eigen::Vector3d p;
        p[0] = dis_points[i][1];
        p[1] = dis_points[i][2];
        p[2] = 0;
        points_raw.push_back(p);
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr left_train_pcd_(new pcl::PointCloud<pcl::PointXYZ>);
    for (int i = 0; i < points_raw.size(); i++)
    {
        pcl::PointXYZRGBA p1;
        pcl::PointXYZ p;
        p.x = points_raw[i][0] - int(points_raw[0][0]);
        p.y = points_raw[i][1] - int(points_raw[0][1]);
        p.z = points_raw[i][2];
        p1.x = points_raw[i][0] - int(points_raw[0][0]);
        p1.y = points_raw[i][1] - int(points_raw[0][1]);
        p1.z = points_raw[i][2];

        left_train_pcd_->push_back(p);
        mycloud_raw.cloud->points.push_back(p1);
    }

    insertLinePoints(*left_train_pcd_, 1);//插值成1m一个的点

    vector<Eigen::Vector3d> points_raw_jiami;

    for (int i = 0; i < left_train_pcd_->points.size(); i++)
    {
        Eigen::Vector3d p;
        p[0] = left_train_pcd_->points[i].x;
        p[1] = left_train_pcd_->points[i].y;
        p[2] = left_train_pcd_->points[i].z;
        points_raw_jiami.push_back(p);
    }

    int points_raw_jiami_n = points_raw_jiami.size();
    int points_raw_n = points_raw.size();
    if (points_raw_jiami[points_raw_jiami_n - 1][0] != points_raw[points_raw_n - 1][0] &&
        points_raw_jiami[points_raw_jiami_n - 1][1] != points_raw[points_raw_n - 1][1])
    {
        Eigen::Vector3d p;
        p[0] = points_raw[points_raw_n - 1][0] - int(points_raw[0][0]);
        p[1] = points_raw[points_raw_n - 1][1] - int(points_raw[0][1]);
        points_raw_jiami.push_back(p);
    }

    for (int i = 0; i < points_raw_jiami.size(); i++)//xyz均需去中心化
    {
        pcl::PointXYZRGBA p;
        p.x = points_raw_jiami[i][0];
        p.y = points_raw_jiami[i][1];
        p.z = points_raw_jiami[i][2];
        mycloud_c.cloud->points.push_back(p);
    }

    MyCloudPtr cloud = std::make_shared<MyCloud>();
    cloud->fileBaseName = mycloud_c.fileBaseName;
    cloud->cloud = mycloud_c.cloud;
    cloud->offset.x() = double(int(points_raw[0][0]));
    cloud->offset.y() = double(int(points_raw[0][1]));
    cloud->toPointCloudGL();

    for (int i = 0; i < dis_points.size(); i++)
    {
        Vector3d stakeId;
        stakeId[0] = int(dis_points[i][0] / 1000);
        stakeId[1] = std::round(fmod(dis_points[i][0], 1000));
        stakeID_distance_2.push_back(stakeId);
    }
    
    this->mycloud = cloud;
    this->stakeID_distance_2 = stakeID_distance_2;
    this->stakeID_distance = stakeID_distance_2;

    MyCloudPtr cloud_raw = std::make_shared<MyCloud>();
    cloud_raw->fileBaseName = mycloud_raw.fileBaseName;
    cloud_raw->cloud = mycloud_raw.cloud;
    cloud_raw->offset.x() = double(int(points_raw[0][0]));
    cloud_raw->offset.y() = double(int(points_raw[0][1]));
    cloud_raw->toPointCloudGL();

    connect(renderWidget_->toolCamera.get(), &ToolCamera::posChanged, this, &AlignmentOutput::update_label_pos, Qt::UniqueConnection);
    QColor color_ = Qt::red;
    Eigen::Vector4i singleColor(color_.red(), color_.green(), color_.blue(), 255);
    cloud_raw->setSingleColor(singleColor);
    cloud_raw->setAttributeMode(RENDER_COLOR_MODE::COLOR_FROM_SINGLE);
    renderWidget_->addPointCloud(cloud_raw);

    for (int i = 0; i < pointsID_biaozhu.size(); i++)
    {
        pointsID_biaozhu[i].label->hide();
    }
    pointsID_biaozhu.clear();

    for (int i = 0; i < points_raw.size(); i++)
    {
        label_points la_po;
        la_po.point_3D.x() = points_raw[i][0] - int(points_raw[0][0]);
        la_po.point_3D.y() = points_raw[i][1] - int(points_raw[0][1]);
        la_po.point_3D.z() = points_raw[i][2];
        la_po.label_text = QString::number(int(stakeID_distance_2[i][0] * 1000 + stakeID_distance_2[i][1]));
        Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(la_po.point_3D);
        QLabel* label = new QLabel(this->renderWidget_);
        label->setAttribute(Qt::WA_TranslucentBackground, true);
        label->setText(la_po.label_text);
        label->setGeometry(label_Pos.x() - 1, label_Pos.y() + 1, 150, 30);
        QFont font("Arial", 10);
        label->setFont(font);
        la_po.label = label;
        pointsID_biaozhu.push_back(la_po);
    }

    /*for (int i = 0; i < pointsID_biaozhu.size(); i++)
    {
        pointsID_biaozhu[i].label->show();
    }*/

    startFitting();//清空所有全局变量，将原始点云按照传入的删除点位索引进行删减，重新进行拟合计算
}

void AlignmentOutput::setContentWidget(RenderWidget* render)
{
    this->renderWidget_ = render;
    connect(renderWidget_->toolCamera.get(), &ToolCamera::posChanged, this, &AlignmentOutput::update_label_pos, Qt::UniqueConnection);
    QColor color_ = Qt::red;
    Eigen::Vector4i singleColor(color_.red(), color_.green(), color_.blue(), 255);
    mycloud->setSingleColor(singleColor);
    mycloud->setAttributeMode(RENDER_COLOR_MODE::COLOR_FROM_SINGLE);
    renderWidget_->addPointCloud(mycloud);

    if (ui->verticalLayout)
    {
        while (auto item = ui->verticalLayout->takeAt(0))
            delete item->widget();
    }
    ui->verticalLayout->addWidget(renderWidget_);
}

void AlignmentOutput::update_label_pos()
{
    for (int i = 0; i < pointsID_biaozhu.size(); i++)
    {
        Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(pointsID_biaozhu[i].point_3D);
        pointsID_biaozhu[i].label->move(label_Pos.x(), label_Pos.y());
    }

    for (int i = 0; i < label_vec.size(); i++)
    {
        Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(label_vec[i].point_3D);
        label_vec[i].label->move(label_Pos.x(), label_Pos.y());
    }

    for (int i = 0; i < label_vec_lines_vertical.size(); i++)
    {
        Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(label_vec_lines_vertical[i].point_3D);
        label_vec_lines_vertical[i].label->move(label_Pos.x(), label_Pos.y());
    }

    for (int i = 0; i < label_vec_100m.size(); i++)
    {
        Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(label_vec_100m[i].point_3D);
        label_vec_100m[i].label->move(label_Pos.x(), label_Pos.y());
    }

    for (int i = 0; i < label_vec_JD.size(); i++)
    {
        Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(label_vec_JD[i].point_3D);
        label_vec_JD[i].label->move(label_Pos.x(), label_Pos.y());
    }

    for (int i = 0; i < label_vec_biazhu.size(); i++)
    {
        for (int j = 0; j < label_vec_biazhu[i].size(); j++)
        {
            Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(label_vec_biazhu[i][j].point_3D);
            label_vec_biazhu[i][j].label->move(label_Pos.x(), label_Pos.y());
        }
    }

    this->renderWidget_->camera->setView(TOP_VIEW);
}

void AlignmentOutput::dis_loc()
{
    connect(renderWidget_->toolCamera.get(), &ToolCamera::posChanged, this, &AlignmentOutput::update_label_pos, Qt::UniqueConnection);

    double dis = ui->lineEdit_6->text().toDouble();

    dis_pro.distance = dis;//记录输入里程

    //std::cout << dis << endl;

    int num = 0;
    num = mycloud->cloud->points.size();


    int section_refID = 0;
    double diff0 = abs((stakeID_distance_2[0][0] * 1000 + stakeID_distance_2[0][1]) - (dis));
    for (int i = 0; i < num; i++)
    {
        double diff = abs((stakeID_distance_2[i][0] * 1000 + stakeID_distance_2[i][1]) - (dis));
        if (diff < diff0)
        {
            section_refID = i;
            diff0 = diff;
        }
    }

    pcl::PointXYZ pt;
    pt.x = mycloud->cloud->points[section_refID].x;
    pt.y = mycloud->cloud->points[section_refID].y;
    pt.z = mycloud->cloud->points[section_refID].z;

    dis_pro.pos[0] = pt.x;//记录标注的三维坐标x
    dis_pro.pos[1] = pt.y;//记录标注的三维坐标y
    dis_pro.pos[2] = pt.z;//记录标注的三维坐标z

    renderWidget_->removeShape("temp_pc");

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

void AlignmentOutput::drawCircle_temp(pcl::PointXYZ& centerPoint, float& R, QString temp_cirle)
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

void AlignmentOutput::addProperty()//添加属性
{
    connect(renderWidget_->toolCamera.get(), &ToolCamera::posChanged, this, &AlignmentOutput::update_label_pos, Qt::UniqueConnection);
    renderWidget_->removeAllShapes();//删除所有矢量标注

    if (ui->lineEdit_7->text() != NULL)
    {
        dis_pro.property = ui->lineEdit_7->text().toStdString();//记录输入属性
    }
    else
    {
        dis_pro.property = ui->comboBox_2->currentText().toStdString();//记录输入属性
    }

    vec_dis_pro.push_back(dis_pro);
    for (int i = 0; i < label_vec.size(); i++)
    {
        label_vec[i].label->hide();
    }
    label_vec.clear();

    for (int i = 0; i < vec_dis_pro.size(); i++)
    {
        label_points la_po;
        la_po.point_3D.x() = vec_dis_pro[i].pos[0];
        la_po.point_3D.y() = vec_dis_pro[i].pos[1];
        la_po.point_3D.z() = vec_dis_pro[i].pos[2];
        la_po.label_text = QString::fromStdString(vec_dis_pro[i].property); 
        Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(la_po.point_3D);

        QLabel* label = new QLabel(this->renderWidget_);
        label->setAttribute(Qt::WA_TranslucentBackground, true);
        label->setText(la_po.label_text);
        label->setGeometry(label_Pos.x() - 1, label_Pos.y() + 1, 150, 30);
        QFont font("Arial", 10);
        label->setFont(font);
        la_po.label = label;
        label_vec.push_back(la_po);
    }
   
    for (int i = 0; i < label_vec.size(); i++)
    {
        label_vec[i].label->show();
    }
}

std::string inline toDxfUnicodeEscape(const char16_t* input) {
    std::ostringstream oss;

    std::wcout << L"Unicode 码点遍历结果:\n";

    for (size_t i = 0; input[i] != u'\0'; ++i) {
        char16_t c = input[i];

        // 输出每个字符的 Unicode 码点
        std::wcout << L"字符[" << i << L"]: ";
        std::wcout << L"U+" << std::hex << std::setw(4) << std::setfill(L'0')
            << static_cast<int>(c) << L" (";
        oss << "\\U+" << std::uppercase << std::setfill('0') << std::setw(4)
            << std::hex << static_cast<int>(c);
        // 处理代理对（Surrogate Pair，用于UTF-16扩展字符）
        if (c >= 0xD800 && c <= 0xDBFF) {  // 高代理项
            char16_t next = input[i + 1];
            if (next >= 0xDC00 && next <= 0xDFFF) {  // 低代理项
                // 计算完整码点（UTF-16转码点公式）
                uint32_t code = 0x10000 + ((c - 0xD800) << 10) + (next - 0xDC00);
                std::wcout << L"代理对 U+" << std::hex << code << L")" << std::endl;
                ++i;  // 跳过下一个字符（已处理）
                continue;
            }
        }
    }
    return oss.str();
}



// 2D 点结构
struct Point2D {
    double x, y;
    Point2D(double x_, double y_) : x(x_), y(y_) {}
};



// 计算两点间距离
double distance(const Point2D& p1, const Point2D& p2) {
    return std::hypot(p2.x - p1.x, p2.y - p1.y);
}

// 线性插值
Point2D interpolate(const Point2D& p1, const Point2D& p2, double t) {
    return Point2D(
        p1.x + t * (p2.x - p1.x),
        p1.y + t * (p2.y - p1.y)
    );
}

// 从多段线等间距采样点
std::vector<Point2D> samplePolylineEquidistant(
    const std::vector<Point2D>& vertices, double stepSize) {

    std::vector<Point2D> sampledPoints;
    if (vertices.empty()) return sampledPoints;

    sampledPoints.push_back(vertices[0]); // 起点
    double remainingDist = stepSize; // 初始步长

    for (size_t i = 1; i < vertices.size(); ++i) {
        const Point2D& prev = vertices[i - 1];
        const Point2D& curr = vertices[i];
        double segmentLength = distance(prev, curr);

        while (remainingDist <= segmentLength) {
            double t = remainingDist / segmentLength;
            sampledPoints.push_back(interpolate(prev, curr, t));
            remainingDist += stepSize;
        }
        remainingDist -= segmentLength;
    }

    return sampledPoints;
}

// 自定义 DXF 读取器
class MyDXFReader : public DRW_Interface {
public:
    std::vector<Point2D> vertices;

    // 必须实现所有纯虚函数
    void addLWPolyline(const DRW_LWPolyline& data) override {
        for (const auto& vertex : data.vertlist) {
            vertices.emplace_back(vertex->x, vertex->y);
        }
    }
    /** Called when header is parsed.  */
    void addHeader(const DRW_Header* data)override {};

    /** Called for every line Type.  */
    void addLType(const DRW_LType& data)override {};
    /** Called for every layer. */
    void addLayer(const DRW_Layer& data)override {};
    /** Called for every dim style. */
    void addDimStyle(const DRW_Dimstyle& data)override {};
    /** Called for every VPORT table. */
    void addVport(const DRW_Vport& data)override {};
    /** Called for every text style. */
    void addTextStyle(const DRW_Textstyle& data)override {};
    /** Called for every AppId entry. */
    void addAppId(const DRW_AppId& data)override {};

    /**
     * Called for every block. Note: all entities added after this
     * command go into this block until endBlock() is called.
     *
     * @see endBlock()
     */
    void addBlock(const DRW_Block& data)override {};

    /**
     * In DWG called when the following entities corresponding to a
     * block different from the current. Note: all entities added after this
     * command go into this block until setBlock() is called already.
     *
     * int handle are the value of DRW_Block::handleBlock added with addBlock()
     */
    void setBlock(const int handle)override {};

    /** Called to end the current block */
    void endBlock()override {};

    /** Called for every point */
    void addPoint(const DRW_Point& data)override {};

    /** Called for every line */
    void addLine(const DRW_Line& data)override {};

    /** Called for every ray */
    void addRay(const DRW_Ray& data)override {};

    /** Called for every xline */
    virtual void addXline(const DRW_Xline& data)override {};

    /** Called for every arc */
    virtual void addArc(const DRW_Arc& data)override {};

    /** Called for every circle */
    virtual void addCircle(const DRW_Circle& data)override {};

    /** Called for every ellipse */
    virtual void addEllipse(const DRW_Ellipse& data)override {};
    /** Called for every polyline start */
    virtual void addPolyline(const DRW_Polyline& data)override {};

    /** Called for every spline */
    virtual void addSpline(const DRW_Spline* data)override {};

    /** Called for every spline knot value */
    virtual void addKnot(const DRW_Entity& data)override {};

    /** Called for every insert. */
    virtual void addInsert(const DRW_Insert& data)override {};

    /** Called for every trace start */
    virtual void addTrace(const DRW_Trace& data)override {};

    /** Called for every 3dface start */
    virtual void add3dFace(const DRW_3Dface& data)override {};

    /** Called for every solid start */
    virtual void addSolid(const DRW_Solid& data)override {};


    /** Called for every Multi Text entity. */
    virtual void addMText(const DRW_MText& data)override {};

    /** Called for every Text entity. */
    virtual void addText(const DRW_Text& data)override {};

    /**
     * Called for every aligned dimension entity.
     */
    virtual void addDimAlign(const DRW_DimAligned* data)override {};
    /**
     * Called for every linear or rotated dimension entity.
     */
    virtual void addDimLinear(const DRW_DimLinear* data)override {};

    /**
     * Called for every radial dimension entity.
     */
    virtual void addDimRadial(const DRW_DimRadial* data)override {};

    /**
     * Called for every diametric dimension entity.
     */
    virtual void addDimDiametric(const DRW_DimDiametric* data)override {};

    /**
     * Called for every angular dimension (2 lines version) entity.
     */
    virtual void addDimAngular(const DRW_DimAngular* data)override {};

    /**
     * Called for every angular dimension (3 points version) entity.
     */
    virtual void addDimAngular3P(const DRW_DimAngular3p* data)override {};

    /**
     * Called for every ordinate dimension entity.
     */
    virtual void addDimOrdinate(const DRW_DimOrdinate* data)override {};

    /**
     * Called for every leader start.
     */
    virtual void addLeader(const DRW_Leader* data)override {};

    /**
     * Called for every hatch entity.
     */
    virtual void addHatch(const DRW_Hatch* data)override {};

    /**
     * Called for every viewport entity.
     */
    virtual void addViewport(const DRW_Viewport& data)override {};

    /**
     * Called for every image entity.
     */
    virtual void addImage(const DRW_Image* data)override {};

    /**
     * Called for every image definition.
     */
    virtual void linkImage(const DRW_ImageDef* data)override {};

    /**
     * Called for every comment in the DXF file (code 999).
     */
    virtual void addComment(const char* comment)override {};

    /**
     * Called for PLOTSETTINGS object definition.
     */
    virtual void addPlotSettings(const DRW_PlotSettings* data)override {};

    virtual void writeHeader(DRW_Header& data)override {};
    virtual void writeBlocks()override {};
    virtual void writeBlockRecords()override {};
    virtual void writeEntities()override {};
    virtual void writeLTypes()override {};
    virtual void writeLayers()override {};
    virtual void writeTextstyles()override {};
    virtual void writeVports()override {};
    virtual void writeDimstyles()override {};
    virtual void writeObjects()override {};
    virtual void writeAppId()override {};
};

class MyDXFAdapter : public DL_CreationAdapter {
public:
    std::vector<std::pair<double, double>> vertices;

    virtual void addPolyline(const DL_PolylineData& data) {
        // 处理多段线数据
    }

    virtual void addVertex(const DL_VertexData& data) {
        // 存储顶点坐标
        vertices.emplace_back(data.x, data.y);
        //std::cout << "Vertex: (" << data.x << ", " << data.y << ")" << std::endl;
    }
};

std::vector<Point> sampleLineSegment(const Point& p1, const Point& p2, double interval) {
    std::vector<Point> samples;
    double dx = p2.x - p1.x;
    double dy = p2.y - p1.y;
    double length = sqrt(dx * dx + dy * dy);
    int steps = static_cast<int>(length / interval);

    for (int i = 0; i <= steps; ++i) {
        double t = i * interval / length;
        samples.emplace_back(
            p1.x + t * dx,
            p1.y + t * dy
        );
    }

    return samples;
}//直线段采样

std::vector<Point> sampleArcSegment(const Point& p1, const Point& p2, double bulge, double interval) {
    std::vector<Point> samples;

    // 计算弦长
    double dx = p2.x - p1.x;
    double dy = p2.y - p1.y;
    double chordLength = sqrt(dx * dx + dy * dy);

    // 计算圆弧参数
    double sagitta = bulge * chordLength / 2.0;
    double radius = (chordLength * chordLength) / (8.0 * sagitta) + sagitta / 2.0;

    // 计算中点
    Point midPoint;
    midPoint.x = (p1.x + p2.x) / 2.0;
    midPoint.y = (p1.y + p2.y) / 2.0;

    // 计算垂直向量
    Point perpendicular;
    perpendicular.x = -(p2.y - p1.y) / chordLength;
    perpendicular.y = (p2.x - p1.x) / chordLength;

    // 计算圆心 - 修正后的方法
    Point center;
    center.x = midPoint.x + perpendicular.x * (radius - sagitta);
    center.y = midPoint.y + perpendicular.y * (radius - sagitta);

    // 剩余代码保持不变...
    double angle = 4.0 * atan(bulge);
    double startAngle = atan2(p1.y - center.y, p1.x - center.x);
    double endAngle = atan2(p2.y - center.y, p2.x - center.x);

    // 确保角度方向正确
    if (bulge > 0 && endAngle < startAngle) endAngle += 2 * M_PI;
    if (bulge < 0 && endAngle > startAngle) endAngle -= 2 * M_PI;

    // 计算圆弧长度并采样
    double arcLength = abs(angle) * radius;
    int steps = static_cast<int>(arcLength / interval);
    double angleStep = angle / steps;

    for (int i = 0; i <= steps; ++i) {
        double currentAngle = startAngle + i * angleStep;
        samples.emplace_back(
            center.x + radius * cos(currentAngle),
            center.y + radius * sin(currentAngle)
        );
    }

    return samples;
}//圆弧段采样

struct Vertex {
    Point point = { 0, 0 };
    double bulge = 0.0;
    //Vertex() = default;  // 默认构造函数
};

std::vector<Point> samplePolyline(const std::vector<Vertex>& vertices, double interval) {
    std::vector<Point> samples;

    for (size_t i = 0; i < vertices.size() - 1; ++i) {
        const auto& v1 = vertices[i];
        const auto& v2 = vertices[i + 1];

        if (v1.bulge == 0.0) {
            // 直线段采样
            auto segmentSamples = sampleLineSegment(v1.point, v2.point, interval);
            samples.insert(samples.end(), segmentSamples.begin(), segmentSamples.end());
        }
        else {
            // 圆弧段采样
            auto segmentSamples = sampleArcSegment(v1.point, v2.point, v1.bulge, interval);
            samples.insert(samples.end(), segmentSamples.begin(), segmentSamples.end());
        }
    }

    std::vector<Vector3d> samples_;
    for (int i = 0; i < samples.size(); i++)
    {
        Vector3d sp;
        sp[0] = samples[i].x;
        sp[1] = samples[i].y;
        samples_.push_back(sp);
    }
    // 去重处理
    samples_.erase(std::unique(samples_.begin(), samples_.end()), samples_.end());

    samples.clear();
    for (int i = 0; i < samples_.size(); i++)
    {
        Point sp;
        sp.x = samples_[i][0];
        sp.y = samples_[i][1];
        samples.push_back(sp);
    }
    return samples;
}


void drawTransitionCurve(DL_Dxf& dxf,         // 添加DL_Dxf参数
    DL_WriterA& dw,
    double startX, double startY,
    double startAngle,
    double Ls, double R,
    int segments = 0) {

    DL_Attributes attrib("0", 256,-1, -1, "BYLAYER");

    segments = Ls / 20;
    // 计算点集
    std::vector<std::array<double, 2>> points;
    for (int i = 0; i <= segments; ++i) {
        double L = Ls * i / segments;
        double x = L - pow(L, 5) / (40 * R * R * Ls * Ls);
        double y = pow(L, 3) / (6 * R * Ls) - pow(L, 7) / (336 * pow(R, 3) * pow(Ls, 3));

        // 坐标旋转和平移
        double rotX = x * cos(startAngle) - y * sin(startAngle) + startX;
        double rotY = x * sin(startAngle) + y * cos(startAngle) + startY;

        points.push_back({ rotX, rotY });
    }

    // 绘制多段线
    dxf.writePolyline(
        dw,
        DL_PolylineData(static_cast<int>(points.size()), 0, 0, 0),  // 添加static_cast
        attrib
    );

    for (const auto& pt : points) {
        dxf.writeVertex(
            dw,
            DL_VertexData(pt[0], pt[1], 0.0, 0.0) // 补全z和bulge参数
        );
    }

    dxf.writePolylineEnd(dw);
}

void drawCircularCurve(DL_Dxf& dxf,          // 添加DL_Dxf参数
    DL_WriterA& dw,
    double startPointX, double startPointY,
    double centerX, double centerY,
    double endPointX, double endPointY,
    double tangentDirection,
    int hand,//顺时针为＋1，逆时针为-1
    int segments_L = 10) {

    DL_Attributes attrib("0", 256,-1, -1, "BYLAYER");

   
    // 计算点集
    std::vector<std::array<double, 2>> points;

    // 计算半径
    double R = std::hypot(startPointX - centerX, startPointY - centerY);

    // 计算起点角度（从圆心到起点）
    double alpha0 = std::atan2(startPointY - centerY, startPointX - centerX);
    double alpha1 = std::atan2(endPointY - centerY, endPointX - centerX);

    // 计算圆心角
    double deltaTheta = abs(alpha0 - alpha1);

    // 验证切线方向是否匹配
    // hand为-1 ，逆时针
    deltaTheta *= -1 * (hand);
    //if (!(std::abs(std::fmod(theoreticalTheta, 2 * M_PI) - std::fmod(tangentDirection, 2 * M_PI)) < 1e-6)) {
    //    deltaTheta *= 1 * (hand); // 调整为顺时针
    //}

    int segments = (deltaTheta*R) / segments_L;
    // 生成离散点
    for (int i = 0; i <= segments; ++i) {
        double angle = alpha0 + (deltaTheta * i) / segments;
        Point pt;
        pt.x = centerX + R * std::cos(angle);
        pt.y = centerY + R * std::sin(angle);
        points.push_back({ pt.x , pt.y });
    }
   /* for (int i = 0; i <= segments; ++i) {
        double angle = startAngle + i * angleStep;
        double x = centerX + radius * cos(angle);
        double y = centerY + radius * sin(angle);
        points.push_back({ x, y });
    }*/

    // 绘制多段线
    dxf.writePolyline(
        dw,
        DL_PolylineData(static_cast<int>(points.size()), 0, 0, 0),  // 添加static_cast
        attrib
    );

    for (const auto& pt : points) {
        dxf.writeVertex(
            dw,
            DL_VertexData(pt[0], pt[1], 0.0, 0.0) // 补全z和bulge参数
        );
    }

    dxf.writePolylineEnd(dw);
}

// 计算缓和曲线终点的切线方向（弧度）
inline double calculateTransitionCurveEndAngle(double Ls, double R) {
    return Ls / (2.0 * R); // 局部切线方向角
}

// 全局切线方向 = 初始方向 + 局部方向角
inline double calculateGlobalEndAngle(double theta0, double Ls, double R) {
    return theta0 + calculateTransitionCurveEndAngle(Ls, R);
}

//// 计算 Clothoid 的 Fresnel 积分（x 分量）
//double clothoid_x(double s, double A, double theta0) {
//    auto integrand = [A, theta0](double t) {
//        return cos(theta0 + t * t / (2.0 * A * A));
//    };
//    double error;
//    double result = gauss_kronrod<double, 15>::integrate(integrand, 0.0, s, 15, 1e-6, &error);
//    return result;
//}
//
//// 计算 Clothoid 的 Fresnel 积分（y 分量）
//double clothoid_y(double s, double A, double theta0) {
//    auto integrand = [A, theta0](double t) {
//        return sin(theta0 + t * t / (2.0 * A * A));
//    };
//    double error;
//    double result = gauss_kronrod<double, 15>::integrate(integrand, 0.0, s, 15, 1e-6, &error);
//    return result;
//}
//
//// 计算误差函数（用于优化）
//double compute_error(double A, double L, const Point& P0, const Point& P1, double theta0) {
//    double x1 = P0.x + clothoid_x(L, A, theta0);
//    double y1 = P0.y + clothoid_y(L, A, theta0);
//    return sqrt(pow(x1 - P1.x, 2) + pow(y1 - P1.y, 2));
//}





inline void fresnel(double t, double& C, double& S) {
    const double eps = 1e-15;
    const double pi_2 = M_PI / 2;       // π/2
    const double pi_2_t2 = pi_2 * t * t; // (π/2)t2

    // 初始化
    C = t;                     // C的初值：t
    S = pi_2 * t * t * t / 6.0;    // S的初值：(π/2)t3/6

    double C_term = t;         // C的当前项
    double S_term = S;         // S的当前项
    double pow_t = t * t * t * t;    // t^4
    int factorial = 6;         // 3! = 6 (已用于S初值)
    int sign = -1;             // 符号交替

    for (int n = 1; n < 50; ++n) {
        factorial *= (2 * n + 1) * (2 * n + 2); // (2n+2)! 
        const double denom = (4 * n + 1) * (4 * n + 3);

        // 计算当前项
        C_term = sign * pow_t * pi_2_t2 / (factorial * (4 * n + 1));
        S_term = sign * pow_t * pi_2_t2 / (factorial * (4 * n + 3));

        // 累加
        C += C_term;
        S += S_term;

        // 收敛检查
        if (std::abs(C_term) < eps && std::abs(S_term) < eps) break;

        // 更新下一项
        pow_t *= t * t;          // t^(4n+4)
        sign *= -1;            // 符号交替
        factorial *= (2 * n + 3);  // 更新阶乘部分
    }

    // 最终修正（S已含π/2系数）
    S *= pi_2;
}



// 生成圆曲线（仅端点+中点）
inline std::vector<Point1> generateArc(
    const Point1& center,
    double radius,
    const Point1& startDir,
    double angle,
    bool outputMidpoint = true
) {
    std::vector<Point1> arc;
    arc.push_back({ center.x + radius * startDir.x,
                   center.y + radius * startDir.y });

    if (outputMidpoint) {
        double midAngle = angle / 2;
        arc.push_back({
            center.x + radius * cos(midAngle) * startDir.x - radius * sin(midAngle) * startDir.y,
            center.y + radius * sin(midAngle) * startDir.x + radius * cos(midAngle) * startDir.y
            });
    }

    arc.push_back({
        center.x + radius * cos(angle) * startDir.x - radius * sin(angle) * startDir.y,
        center.y + radius * sin(angle) * startDir.x + radius * cos(angle) * startDir.y
        });
    return arc;
}

// 导出为DXF格式
inline void exportToDXF(const std::vector<Point1>& points, const std::string& filename) {
    std::ofstream dxf(filename);
    if (!dxf.is_open()) {
        std::cerr << "无法创建DXF文件!" << std::endl;
        return;
    }

    // DXF头
    dxf << "0\nSECTION\n2\nENTITIES\n";

    // 多段线
    dxf << "0\nPOLYLINE\n";
    dxf << "8\n0\n";    // 图层0
    dxf << "66\n1\n";   // 顶点跟随
    dxf << "10\n0\n20\n0\n30\n0\n"; // 虚拟起点

    // 顶点
    for (const auto& p : points) {
        dxf << "0\nVERTEX\n";
        dxf << "8\n0\n";
        dxf << "10\n" << p.x << "\n20\n" << p.y << "\n30\n0\n";
    }

    // 结束
    dxf << "0\nSEQEND\n";
    dxf << "0\nENDSEC\n0\nEOF\n";
    dxf.close();
}


// 计算两点之间距离
double distance(const DL_VertexData& p1, const DL_VertexData& p2) {
    return sqrt(pow(p2.x - p1.x, 2) + pow(p2.y - p1.y, 2));
}

// 计算圆弧的凸度值
double calculateBulge(const DL_VertexData& start,
    const DL_VertexData& end,
    const DL_ArcData& arc) {
    double chord = distance(start, end);
    double radius = arc.radius;

    // 计算包含角度(弧度)
    double angle = 2.0 * asin(chord / (2.0 * radius));

    // 确定圆弧方向
    bool clockwise = (arc.angle1 > arc.angle2);
    if (!clockwise && (arc.angle2 - arc.angle1) < 360.0) {
        clockwise = ((arc.angle2 - arc.angle1) > 180.0);
    }

    double bulge = tan(angle / 4.0);
    return clockwise ? -bulge : bulge;
}

// 获取多段线顶点(示例实现)
std::vector<DL_VertexData> getPolylineVertices(const DL_PolylineData& pl) {
    std::vector<DL_VertexData> vertices;
    // 这里需要根据实际情况从多段线数据获取顶点
    // 示例: 假设我们已经存储了顶点数据
    return vertices;
}

// 合并多段线和圆弧为单一POLYLINE
void mergeEntitiesToPolyline(DL_WriterA& dw,
    DL_Dxf& dxf,
    const std::vector<DL_PolylineData>& polylines,
    const std::vector<DL_ArcData>& arcs) {
    if (polylines.empty() && arcs.empty()) return;

    // 计算总顶点数
    size_t vertexCount = 0;
    for (const auto& pl : polylines) {
        vertexCount += pl.number; // 多段线的顶点数
    }
    vertexCount += arcs.size();   // 每个圆弧贡献一个顶点

    // 开始POLYLINE
    dxf.writePolyline(
        dw,
        DL_PolylineData(vertexCount, 0, 0, 0), // 顶点数, 标志位
        DL_Attributes("0", 256, -1, -1, "BYLAYER"));

    // 合并处理所有实体
    DL_VertexData lastPoint = { 0, 0, 0, 0 };
    bool firstEntity = true;

    // 处理多段线
    for (const auto& pl : polylines) {
        // 这里需要实际获取多段线的顶点数据
        // 假设我们有一个函数 getPolylineVertices() 来获取顶点
        auto vertices = getPolylineVertices(pl);

        if (vertices.empty()) continue;

        if (firstEntity) {
            // 写入第一个顶点（不带凸度）
            dxf.writeVertex(dw, vertices[0]);
            lastPoint = vertices[0];
            firstEntity = false;
        }

        // 写入后续顶点
        for (size_t i = 1; i < vertices.size(); ++i) {
            dxf.writeVertex(dw, vertices[i]);
            lastPoint = vertices[i];
        }
    }

    // 处理圆弧
    for (const auto& arc : arcs) {
        // 计算圆弧起点和终点
        DL_VertexData start, end;

        // 计算起点
        start.x = arc.cx + arc.radius * cos(arc.angle1 * M_PI / 180.0);
        start.y = arc.cy + arc.radius * sin(arc.angle1 * M_PI / 180.0);
        start.z = arc.cz;

        // 计算终点
        end.x = arc.cx + arc.radius * cos(arc.angle2 * M_PI / 180.0);
        end.y = arc.cy + arc.radius * sin(arc.angle2 * M_PI / 180.0);
        end.z = arc.cz;

        if (firstEntity) {
            // 写入第一个顶点（不带凸度）
            dxf.writeVertex(dw, start);
            lastPoint = start;
            firstEntity = false;
        }
        else {
            // 检查连续性
            if (distance(lastPoint, start) > 1e-6) {
                // 如果不连续，插入连接线段
                dxf.writeVertex(dw, start);
            }
        }

        // 计算并写入带凸度的终点
        double bulge = calculateBulge(start, end, arc);
        DL_VertexData arcEnd = end;
        arcEnd.bulge = bulge;
        dxf.writeVertex(dw, arcEnd);

        lastPoint = end;
    }

    // 结束POLYLINE
    dxf.writePolylineEnd(dw);
}

inline vector<vector<Vector3d>> calcuateHandongEdges(vector<Vector3d>handongchaqi)//计算涵洞插旗线段
{
    if ((handongchaqi[2][0] * handongchaqi[1][1] - handongchaqi[2][1] * handongchaqi[1][0]) < 0)//垂线朝前进方向右边，将其修正为左边
    {
        handongchaqi[1][0] = -handongchaqi[1][0];
        handongchaqi[1][1] = -handongchaqi[1][1];
    }

    vector<vector<Vector3d>> handongcahqi;
    vector<Vector3d>startEdge;
    Vector3d startEdge0, startEdge1;
    startEdge0[0] = handongchaqi[0][0] + 11.25 * handongchaqi[1][0];
    startEdge0[1] = handongchaqi[0][1] + 11.25 * handongchaqi[1][1];

    startEdge1[0] = handongchaqi[0][0] - 11.25 * handongchaqi[1][0];
    startEdge1[1] = handongchaqi[0][1] - 11.25 * handongchaqi[1][1];

    startEdge.push_back(startEdge0);
    startEdge.push_back(startEdge1);

    Vector3d start_normal_0_1 = (startEdge[0] - startEdge[1]) / 22.5;
    Vector3d chuizhi_start_normal_0_1;
    chuizhi_start_normal_0_1[0] = -start_normal_0_1[1];
    chuizhi_start_normal_0_1[1] = start_normal_0_1[0];
    Vector3d v1,v2;
    v1 = 2.75 * (cos(3 * PI / 4) * start_normal_0_1 + sin(3 * PI / 4) * chuizhi_start_normal_0_1);
    v2 = 2.75 * (cos(-3 * PI / 4) * start_normal_0_1 + sin(-3 * PI / 4) * chuizhi_start_normal_0_1);
    
    vector<Vector3d> edge1, edge2;
    edge1.push_back(startEdge[1]);
    edge2.push_back(startEdge[1]);
    Vector3d edge1_p, edge2_p;
    edge1_p[0] = startEdge[1][0] + v1[0];
    edge1_p[1] = startEdge[1][1] + v1[1];
    edge1.push_back(edge1_p);

    edge2_p[0] = startEdge[1][0] + v2[0];
    edge2_p[1] = startEdge[1][1] + v2[1];
    edge2.push_back(edge2_p);

    handongcahqi.push_back(edge1);
    handongcahqi.push_back(edge2);

    Vector3d start_normal_1_0 = (startEdge[1] - startEdge[0]) / 22.5;
    Vector3d chuizhi_start_normal_1_0;
    chuizhi_start_normal_1_0[0] = -start_normal_1_0[1];
    chuizhi_start_normal_1_0[1] = start_normal_1_0[0];
    Vector3d v3,v4;
    v3 = 2.75 * (cos(3 * PI / 4) * start_normal_1_0 + sin(3 * PI / 4) * chuizhi_start_normal_1_0);
    v4 = 2.75 * (cos(-3 * PI / 4) * start_normal_1_0 + sin(-3 * PI / 4) * chuizhi_start_normal_1_0);
   
    vector<Vector3d> edge3,edge4;
    edge3.push_back(startEdge[0]);
    edge4.push_back(startEdge[0]);
    Vector3d edge3_p, edge4_p;
    edge3_p[0] = startEdge[0][0] + v3[0];
    edge3_p[1] = startEdge[0][1] + v3[1];
    edge3.push_back(edge3_p);

    edge4_p[0] = startEdge[0][0] + v4[0];
    edge4_p[1] = startEdge[0][1] + v4[1];
    edge4.push_back(edge4_p);

    handongcahqi.push_back(edge3);
    handongcahqi.push_back(edge4);
  
    vector<Vector3d> edge5;
    edge5.push_back(startEdge0);
    edge5.push_back(startEdge1);
    handongcahqi.push_back(edge5);

    vector<Vector3d> edge6;
    Vector3d p6_start;
    Vector3d p6_end;
    p6_start[0]=startEdge0[0]+ 5.5 * handongchaqi[1][0];
    p6_start[1] = startEdge0[1] + 5.5 * handongchaqi[1][1];

    p6_end[0] = startEdge0[0] + 27.5 * handongchaqi[1][0];
    p6_end[1] = startEdge0[1] + 27.5 * handongchaqi[1][1];

    edge6.push_back(p6_start);
    edge6.push_back(p6_end);
    handongcahqi.push_back(edge6);
    return handongcahqi;
}

inline vector<vector<Vector3d>> calcuateBridgeEdges(vector<Vector3d>startEdge, vector<Vector3d>endEdge)//计算特大桥插旗的四条边界线段
{
    Vector3d flag_direction_start = endEdge[0] - startEdge[0];
    Vector3d flag_direction_end = startEdge[0] - endEdge[0];

    vector<vector<Vector3d>> BridgeEdges;
    double dis_startEdge = sqrt((startEdge[0][0] - startEdge[1][0]) * (startEdge[0][0] - startEdge[1][0]) +
        (startEdge[0][1] - startEdge[1][1]) * (startEdge[0][1] - startEdge[1][1]));


    Vector3d start_normal_0_1 = (startEdge[0] - startEdge[1]) / dis_startEdge;
    Vector3d chuizhi_start_normal_0_1;
    chuizhi_start_normal_0_1[0] = -start_normal_0_1[1];
    chuizhi_start_normal_0_1[1] = start_normal_0_1[0];
    Vector3d v1;
    v1 = 2.75 * (cos(3 * PI / 4) * start_normal_0_1 + sin(3 * PI / 4) * chuizhi_start_normal_0_1);
    double cross1 = start_normal_0_1[0] * flag_direction_start[1] - start_normal_0_1[1] * flag_direction_start[0];
    double cross2 = start_normal_0_1[0] * v1[1] - start_normal_0_1[1] * v1[0];
    if (cross1 * cross2 > 0)
    {
        v1 = 2.75 * (cos(-3 * PI / 4) * start_normal_0_1 + sin(-3 * PI / 4) * chuizhi_start_normal_0_1);
    }
    vector<Vector3d> edge1;
    edge1.push_back(startEdge[1]);
    Vector3d edge1_p;
    edge1_p[0] = startEdge[1][0] + v1[0];
    edge1_p[1] = startEdge[1][1] + v1[1];
    edge1.push_back(edge1_p);
    BridgeEdges.push_back(edge1);

    Vector3d start_normal_1_0 = (startEdge[1] - startEdge[0]) / dis_startEdge;
    Vector3d chuizhi_start_normal_1_0;
    chuizhi_start_normal_1_0[0] = -start_normal_1_0[1];
    chuizhi_start_normal_1_0[1] = start_normal_1_0[0];
    Vector3d v2;
    v2 = 2.75 * (cos(3 * PI / 4) * start_normal_1_0 + sin(3 * PI / 4) * chuizhi_start_normal_1_0);
    cross1 = start_normal_1_0[0] * flag_direction_start[1] - start_normal_1_0[1] * flag_direction_start[0];
    cross2 = start_normal_1_0[0] * v2[1] - start_normal_1_0[1] * v2[0];
    if (cross1 * cross2 > 0)
    {
        v2 = 2.75 * (cos(-3 * PI / 4) * start_normal_1_0 + sin(-3 * PI / 4) * chuizhi_start_normal_1_0);
    }
    vector<Vector3d> edge2;
    edge2.push_back(startEdge[0]);
    Vector3d edge2_p;
    edge2_p[0] = startEdge[0][0] + v2[0];
    edge2_p[1] = startEdge[0][1] + v2[1];
    edge2.push_back(edge2_p);
    BridgeEdges.push_back(edge2);


    double dis_endEdge = sqrt((endEdge[0][0] - endEdge[1][0]) * (endEdge[0][0] - endEdge[1][0]) +
        (endEdge[0][1] - endEdge[1][1]) * (endEdge[0][1] - endEdge[1][1]));

    Vector3d end_normal_0_1 = (endEdge[0] - endEdge[1]) / dis_endEdge;
    Vector3d chuizhi_end_normal_0_1;
    chuizhi_end_normal_0_1[0] = -end_normal_0_1[1];
    chuizhi_end_normal_0_1[1] = end_normal_0_1[0];
    Vector3d v3;
    v3 = 2.75 * (cos(3 * PI / 4) * end_normal_0_1 + sin(3 * PI / 4) * chuizhi_end_normal_0_1);
    cross1 = end_normal_0_1[0] * flag_direction_end[1] - end_normal_0_1[1] * flag_direction_end[0];
    cross2 = end_normal_0_1[0] * v3[1] - end_normal_0_1[1] * v3[0];
    if (cross1 * cross2 > 0)
    {
        v3 = 2.75 * (cos(-3 * PI / 4) * end_normal_0_1 + sin(-3 * PI / 4) * chuizhi_end_normal_0_1);
    }
    vector<Vector3d> edge3;
    edge3.push_back(endEdge[1]);
    Vector3d edge3_p;
    edge3_p[0] = endEdge[1][0] + v3[0];
    edge3_p[1] = endEdge[1][1] + v3[1];
    edge3.push_back(edge3_p);
    BridgeEdges.push_back(edge3);

    Vector3d end_normal_1_0 = (endEdge[1] - endEdge[0]) / dis_endEdge;
    Vector3d chuizhi_end_normal_1_0;
    chuizhi_end_normal_1_0[0] = -end_normal_1_0[1];
    chuizhi_end_normal_1_0[1] = end_normal_1_0[0];
    Vector3d v4;
    v4 = 2.75 * (cos(3 * PI / 4) * end_normal_1_0 + sin(3 * PI / 4) * chuizhi_end_normal_1_0);
    cross1 = end_normal_1_0[0] * flag_direction_end[1] - end_normal_1_0[1] * flag_direction_end[0];
    cross2 = end_normal_1_0[0] * v4[1] - end_normal_1_0[1] * v4[0];
    if (cross1 * cross2 > 0)
    {
        v4 = 2.75 * (cos(-3 * PI / 4) * end_normal_1_0 + sin(-3 * PI / 4) * chuizhi_end_normal_1_0);
    }
    vector<Vector3d> edge4;
    edge4.push_back(endEdge[0]);
    Vector3d edge4_p;
    edge4_p[0] = endEdge[0][0] + v4[0];
    edge4_p[1] = endEdge[0][1] + v4[1];
    edge4.push_back(edge4_p);
    BridgeEdges.push_back(edge4);

    return BridgeEdges;
}

// 转换函数
inline std::string toDxfUnicodeEscape1(const std::string& utf8Str) {
    std::wstring_convert<std::codecvt_utf8<wchar_t>> conv;
    std::wstring ws = conv.from_bytes(utf8Str);

    std::string result;
    for (wchar_t wc : ws) {
        if (wc < 128) {
            result += static_cast<char>(wc);
        }
        else {
            char buf[16];
            snprintf(buf, sizeof(buf), "\\U+%04X", wc);
            result += buf;
        }
    }
    return result;
}

void AlignmentOutput::saveMdb()
{
    // 1. 让用户选择输出的 MDB 文件路径
    QString mdbFilePath = QFileDialog::getSaveFileName(
        nullptr, // 父窗口设为 nullptr
        QString("Save as MDB File"), // 对话框标题
        QString(), // 默认路径为空
        QString("MDB Files (*.mdb);;All Files (*.*)") // 文件过滤器
    );

    // 如果用户取消选择（路径为空），则退出
    if (mdbFilePath.isEmpty()) {
        std::cout << "MDB file selection canceled by user." << std::endl;
        return;
    }

    // 使用 QTextCodec 将字符串转换为 ANSI 编码（GBK） 
    QTextCodec* codec = QTextCodec::codecForName("GBK");
    QString headerLine = QString("%1").arg(mdbFilePath);
    std::string headerGbk = codec->fromUnicode(headerLine).toStdString();

    QString headerLine1 = QString("%1").arg("曲线表");
    std::string headerGbk1 = codec->fromUnicode(headerLine1).toStdString();

    importSpaceDelimitedTxtToMdb("out_txt_file_alignmets.txt", headerGbk, headerGbk1);

    headerLine1 = QString("%1").arg("曲线拨距");
    headerGbk1 = codec->fromUnicode(headerLine1).toStdString();
    importSpaceDelimitedTxtToMdb("diff_alignmets.txt", headerGbk, headerGbk1);

    // 保存成功提示
    QMessageBox::information(nullptr,
        tr("Save Successful"),
        tr("alignmentParameters file has been saved to:\n%1").arg(headerLine)
    );
}

void AlignmentOutput::saveDxf()//保存Dxf
{
    // 弹出“另存为”对话框，让用户选择 DXF 文件名和路径
    QString fileName = QFileDialog::getSaveFileName(
        nullptr,
        tr("Save as DXF"),
        QString(),
        tr("AutoCAD Drawing (*.dxf)")
    );
    if (fileName.isEmpty())
        return;   // 用户取消

    // 宽字符形式直接获取码点
    const char16_t* wstr = u"测试";
    std::cout << "测: U+" << std::hex << std::setw(4) << std::setfill('0')
        << static_cast<int>(wstr[0]) << "\n"
        << "试: U+" << static_cast<int>(wstr[1]) << std::endl;

    system("chcp 65001");

    DL_Dxf dxf;
    DL_WriterA* dw = dxf.out(fileName.toUtf8().constData(), DL_Codes::AC1015); // 尝试更改 DXF 版本
    if (dw == nullptr) {
        std::cerr << "Failed to open the DXF file for writing." << std::endl;
    }

    // section header:
    dxf.writeHeader(*dw);
    dw->sectionEnd();

    // section tables:
    dw->sectionTables();

    // VPORT:
    dxf.writeVPort(*dw);

    // 1. 定义虚线模式
   double dashPattern[2] = { 5.0, -2.0 };  // 5单位实线，2单位空白

   // 2. 创建线型定义
   DL_LinetypeData dashedLine(
       "MYDASHED",      // 使用自定义名称避免冲突
       "My Dashed Line",
       2,               // 标志位
       2,               // 2个元素
       7.0,             // 总长度(5+2)
       dashPattern      // 模式数组
   );

    // LTYPE:
    dw->tableLinetypes(1);
    dxf.writeLinetype(*dw, DL_LinetypeData("CONTINUOUS", "Continuous", 0, 0, 0.0));
    dxf.writeLinetype(*dw, DL_LinetypeData("BYLAYER", "", 0, 0, 0.0));
    dxf.writeLinetype(*dw, DL_LinetypeData("BYBLOCK", "", 0, 0, 0.0));
    dxf.writeLinetype(*dw, DL_LinetypeData("DASHED", "", 0, 0, 0.0));
    dxf.writeLinetype(*dw, dashedLine);
    dw->tableEnd();

    // LAYER:
    dw->tableLayers(1);
    dxf.writeLayer(
        *dw,
        DL_LayerData("0", 0),
        DL_Attributes("", 1, 0x00ff0000, 15, "CONTINUOUS")
    );
    dxf.writeLayer(
        *dw,
        DL_LayerData(toDxfUnicodeEscape(u"涵洞插旗").c_str(), 0),
        DL_Attributes("", 1, 0x00ff0000, 15, "CONTINUOUS")
    );
    // 4. 确保线型被引用(重要!)
   dxf.writeLayer(*dw,
       DL_LayerData("2", 2),  // 图层名，标志
       DL_Attributes("", 0, 0, 0, "BYLAYER"));
    

    dw->tableEnd();

    // STYLE:
    dw->tableStyle(1);
    DL_StyleData style("Standard", 0, 0.0, 1.0, 0.0, 0, 0.0, toDxfUnicodeEscape(u"宋体").c_str(), "");
    style.bold = false;
    style.italic = false;

    dxf.writeStyle(*dw, style);
    /* dxf.writeStyle(*dw, style2);*/
    dw->tableEnd();

    // VIEW:
    dxf.writeView(*dw);

    // UCS:
    dxf.writeUcs(*dw);

    // APPID:
    dw->tableAppid(1);
    dxf.writeAppid(*dw, "ACAD");
    dw->tableEnd();

    // DIMSTYLE:
    dxf.writeDimStyle(*dw, 2.5, 0.625, 0.625, 0.625, 2.5);

    // BLOCK_RECORD:
    dxf.writeBlockRecord(*dw);
    dw->tableEnd();

    dw->sectionEnd();

    // BLOCK:
    dw->sectionBlocks();
    dxf.writeBlock(*dw, DL_BlockData("*Model_Space", 0, 0.0, 0.0, 0.0));
    dxf.writeEndBlock(*dw, "*Model_Space");
    dxf.writeBlock(*dw, DL_BlockData("*Paper_Space", 0, 0.0, 0.0, 0.0));
    dxf.writeEndBlock(*dw, "*Paper_Space");
    dxf.writeBlock(*dw, DL_BlockData("*Paper_Space0", 0, 0.0, 0.0, 0.0));
    dxf.writeEndBlock(*dw, "*Paper_Space0");
    dw->sectionEnd();

    // ENTITIES:
    dw->sectionEntities();

    DL_Attributes attributes("0", 256, -1, -1, "BYLAYER");
    DL_Attributes attributes2(toDxfUnicodeEscape(u"涵洞插旗").c_str(), 0, -1, -1, "BYBLOCK");

    size_t vertexCount = 0;
    for (int i = 0; i < alignments.size(); i++)//缓和曲线
    {
        int Vertex_num_alignment = alignments[i].size();
        // 创建多段线数据
        DL_PolylineData plData_a(Vertex_num_alignment, 0, 0, 0); // 5个顶点，不闭合
        // 写入多段线
        dxf.writePolyline(*dw, plData_a, DL_Attributes("0", 256, -1, -1, "BYLAYER"));
         //写入顶点
        vertexCount += Vertex_num_alignment;
        for (int j = 0; j < Vertex_num_alignment; j++)
        {
            dxf.writeVertex(*dw, DL_VertexData(alignments[i][j].x + mycloud->offset.x(), alignments[i][j].y + mycloud->offset.y(), 0));
        }
    }//写入直线与缓和曲线

    for (int i = 0; i < arcs.size(); i++)//圆弧
    {
        DL_ArcData arc(arcs[i].cx + mycloud->offset.x(), arcs[i].cy + mycloud->offset.y(), 0.0, arcs[i].r, arcs[i].startAng, arcs[i].endAng);
        dxf.writeArc(*dw, arc, DL_Attributes("0", 256, -1, -1, "BYLAYER"));
    }
    
    for (int i = 0; i < lines_intersections_op.size(); i++)//切线
    {
        int VertexNum = lines_intersections_op[i].size();

        // 创建多段线数据
        DL_PolylineData plData1(VertexNum, 0, 0, 0); // 5个顶点，不闭合

        DL_Attributes att("0", 220, -1, -1, "BYLAYER");
        att.setLinetype("MYDASHED");
        att.setLinetypeScale(0.5);
        att.setWidth(0.0);          // LWPOLYLINE必须指定线宽
        // 写入多段线

        dxf.writePolyline(*dw, plData1, att);

        // 写入顶点
        for (int j = 0; j < VertexNum; j++)
        {
            dxf.writeVertex(*dw, DL_VertexData(lines_intersections_op[i][j][0] + mycloud->offset.x(), lines_intersections_op[i][j][1] + mycloud->offset.y(), 0));
        }

        dxf.writePolylineEnd(*dw);
    }

    for (int i = 0; i < lines_intersections_vertical_op.size(); i++)//五大桩
    {
        int VertexNum = lines_intersections_vertical_op[i].size();

        // 创建多段线数据
        DL_PolylineData plData2(VertexNum, 0, 0, 0); // 5个顶点，不闭合

        // 写入多段线
        dxf.writePolyline(*dw, plData2, DL_Attributes("0", 7, -1, -1, "BYLAYER"));

        // 写入顶点
        for (int j = 0; j < VertexNum; j++)
        {
            dxf.writeVertex(*dw, DL_VertexData(lines_intersections_vertical_op[i][j][0] + mycloud->offset.x(), lines_intersections_vertical_op[i][j][1] + mycloud->offset.y(), 0));
        }

        dxf.writePolylineEnd(*dw);

        double ipx = (lines_intersections_vertical_op[i][0][0] + lines_intersections_vertical_op[i][1][0]) / 2 + mycloud->offset.x();
        double ipy = (lines_intersections_vertical_op[i][0][1] + lines_intersections_vertical_op[i][1][1]) / 2 + mycloud->offset.y();
        
        Point1 P1(lines_intersections_vertical_op[i][0][0] + mycloud->offset.x(), lines_intersections_vertical_op[i][0][1] + mycloud->offset.y());
        Point1 P2(lines_intersections_vertical_op[i][1][0] + mycloud->offset.x(), lines_intersections_vertical_op[i][1][1] + mycloud->offset.y());
        double theta1 = calculateTangentAngle(P1.x, P1.y, P2.x, P2.y);
       
        dxf.writeText(*dw, DL_TextData(
            ipx, ipy, 0.0,
            ipx, ipy, 0,
            5.5, 0.8, 0, 1, 0, lines_intersections_vertical_stakeID_op[i], 
            std::string("STANDARD"), theta1), 
            DL_Attributes("0", 7, -1, -1, "BYLAYER"));
    }

    for (int i = 0; i < lines_100m_vertical_op.size(); i++)//百米桩 起点和终点在百米桩里面，标注标记时不用做位置调整
    {
        int VertexNum = lines_100m_vertical_op[i].size();

        // 创建多段线数据
        DL_PolylineData plData2(VertexNum, 0, 0, 0); // 5个顶点，不闭合

        // 写入多段线
        dxf.writePolyline(*dw, plData2, DL_Attributes("0", 7, -1, -1, "BYLAYER"));

        // 写入顶点
        for (int j = 0; j < VertexNum; j++)
        {
            dxf.writeVertex(*dw, DL_VertexData(lines_100m_vertical_op[i][j][0] + mycloud->offset.x(), lines_100m_vertical_op[i][j][1] + mycloud->offset.y(), 0));
        }

        dxf.writePolylineEnd(*dw);

        if (i > 0 && (i + 1) < lines_100m_vertical_op.size())//百米桩标注位置做调整
        {
            double ipx = lines_100m_vertical_op[i][1][0] + mycloud->offset.x();
            double ipy = lines_100m_vertical_op[i][1][1] + mycloud->offset.y();

            Vector3d start_normal_0_1 = (lines_100m_vertical_op[i][0] - lines_100m_vertical_op[i][1]) / 3.6;
            Vector3d chuizhi_start_normal_0_1;
            chuizhi_start_normal_0_1[0] = -start_normal_0_1[1];
            chuizhi_start_normal_0_1[1] = start_normal_0_1[0];
            Vector3d v1, v2;
            v1 = 4.0208 * (cos(137 * PI / 180) * start_normal_0_1 + sin(137 * PI / 180) * chuizhi_start_normal_0_1);
            v2 = 4.0208 * (cos(-137 * PI / 180) * start_normal_0_1 + sin(-137 * PI / 180) * chuizhi_start_normal_0_1);
            Vector3d edge1_p, edge2_p;
            edge1_p[0] = ipx + v1[0];
            edge1_p[1] = ipy + v1[1];
            edge2_p[0] = ipx + v2[0];
            edge2_p[1] = ipy + v2[1];
            if (edge1_p[1] > edge2_p[1])
            {
                ipx = edge2_p[0];
                ipy = edge2_p[1];
            }
            else
            {
                ipx = edge1_p[0];
                ipy = edge1_p[1];
            }

            Point1 P1(lines_100m_vertical_op[i][0][0] + mycloud->offset.x(), lines_100m_vertical_op[i][0][1] + mycloud->offset.y());
            Point1 P2(lines_100m_vertical_op[i][1][0] + mycloud->offset.x(), lines_100m_vertical_op[i][1][1] + mycloud->offset.y());
            double theta1 = calculateTangentAngle(P1.x, P1.y, P2.x, P2.y);

            dxf.writeText(*dw, DL_TextData(
                ipx, ipy, 0.0,
                ipx, ipy, 0,
                5.5, 0.8, 0, 1, 0, lines_100m_vertical_stakeID_op[i],
                std::string("STANDARD"), theta1),
                DL_Attributes("0", 7, -1, -1, "BYLAYER"));
        }
        else
        {
            double ipx = (lines_100m_vertical_op[i][0][0] + lines_100m_vertical_op[i][1][0]) / 2 + mycloud->offset.x();
            double ipy = (lines_100m_vertical_op[i][0][1] + lines_100m_vertical_op[i][1][1]) / 2 + mycloud->offset.y();

            Point1 P1(lines_100m_vertical_op[i][0][0] + mycloud->offset.x(), lines_100m_vertical_op[i][0][1] + mycloud->offset.y());
            Point1 P2(lines_100m_vertical_op[i][1][0] + mycloud->offset.x(), lines_100m_vertical_op[i][1][1] + mycloud->offset.y());
            double theta1 = calculateTangentAngle(P1.x, P1.y, P2.x, P2.y);
            dxf.writeText(*dw, DL_TextData(
                ipx, ipy, 0.0,
                ipx, ipy, 0,
                5.5, 0.8, 0, 1, 0, lines_100m_vertical_stakeID_op[i],
                std::string("STANDARD"), theta1),
                DL_Attributes("0", 7, -1, -1, "BYLAYER"));
        }
    }

    for (int i = 0; i < label_vec_JD.size(); i++)//交点标注
    {
        // 创建转换器
        std::wstring_convert<std::codecvt_utf8_utf16<char16_t>, char16_t> converter;

        // 转换为 UTF-16
        std::u16string utf16_str = converter.from_bytes(label_vec_JD[i].label_text.toUtf8().toStdString());

        // 获取 const char16_t*
        const char16_t* utf16_cstr = utf16_str.c_str();

        DL_ArcData arc(label_vec_JD[i].point_3D[0]+mycloud->offset.x(), label_vec_JD[i].point_3D[1] + mycloud->offset.y(), 0.0, 2.2, 0, 360);
        dxf.writeArc(*dw, arc, DL_Attributes("0", 220, -1, -1, "BYLAYER"));

        
        Point1 P1(arcs[i].cx + mycloud->offset.x(), arcs[i].cy + mycloud->offset.y());
        Point1 P2(label_vec_JD[i].point_3D[0] + mycloud->offset.x(), label_vec_JD[i].point_3D[1] + mycloud->offset.y());
        double theta1 = calculateTangentAngle(P1.x, P1.y, P2.x, P2.y);

        Point1 nor = P2 - P1;
        nor.x = nor.x / distance(P1, P2);
        nor.y = nor.y / distance(P1, P2);

        double ipx = label_vec_JD[i].point_3D[0] + 3 * nor.x + mycloud->offset.x();
        double ipy = label_vec_JD[i].point_3D[1] + 3 * nor.y + mycloud->offset.y();

        dxf.writeText(*dw, DL_TextData(
            ipx, ipy, 0.0,
            ipx, ipy, 0,
            5.5, 0.8, 0, 1, 0, toDxfUnicodeEscape(utf16_cstr).c_str(),
            std::string("STANDARD"), theta1-PI/2),
            DL_Attributes("0", 7, -1, -1, "BYLAYER"));
    }

    for (int i = 0; i < label_vec_biazhu.size(); i++)//交点信息标注
    {
        std::string merged_text;
        double ipx = 0, ipy = 0, apx = 0, apy = 0;
        double ang = 0;
        for (int j = 0; j < label_vec_biazhu[i].size(); j++)
        {
            merged_text += label_vec_biazhu[i][j].label_text.toUtf8().toStdString() + std::string("\n");
          
            ipx += label_vec_biazhu[i][j].point_3D[0] + mycloud->offset.x();
            ipy += label_vec_biazhu[i][j].point_3D[1] + mycloud->offset.y();
            apx += label_vec_biazhu[i][j].point_3D[0] + mycloud->offset.x();
            apy += label_vec_biazhu[i][j].point_3D[1] + mycloud->offset.y();
            ang += label_vec_biazhu[i][j].ang;
        }

        int num = label_vec_biazhu[i].size();
        ipx = ipx / num;
        ipy = ipy / num;
        apx = apx / num;
        apy = apy / num;
        ang = ang / num;

        // 转换为 DXF 兼容格式
        std::wstring_convert<std::codecvt_utf8_utf16<char16_t>, char16_t> converter;
        std::u16string utf16_str = converter.from_bytes(merged_text);
        std::string dxf_escaped = toDxfUnicodeEscape(utf16_str.c_str());

        Point1 P1(arcs[i].cx + mycloud->offset.x(), arcs[i].cy + mycloud->offset.y());
        Point1 P2(label_vec_JD[i].point_3D[0] + mycloud->offset.x(), label_vec_JD[i].point_3D[1] + mycloud->offset.y());
        double theta1 = calculateTangentAngle(P1.x, P1.y, P2.x, P2.y);

        Point1 nor = P2 - P1;
        nor.x = nor.x / distance(P1, P2);
        nor.y = nor.y / distance(P1, P2);

        ipx = label_vec_JD[i].point_3D[0] + 65 * nor.x + mycloud->offset.x();
        ipy = label_vec_JD[i].point_3D[1] + 65 * nor.y + mycloud->offset.y();

        dxf.writeMText(*dw, DL_MTextData(
            ipx, ipy, 0.0,
            apx, apy, 0,
            5.5, 5.0,
            5, //正中
            1, 
            2, 
            1,
            dxf_escaped.c_str(),
            std::string("STANDARD"),
            theta1 - PI / 2),
            DL_Attributes("0", 7, -1, -1, "BYLAYER"));
    }

    //插旗
    for (int i = 0; i < chaqiPara_vec.size(); i++)
    {
        if (chaqiPara_vec[i].start != chaqiPara_vec[i].end)
        {
            vector<Vector3d> tedaqiaochaqiPoints;//特大桥插旗
            tedaqiaochaqiPoints = tedaqiaochaqi(chaqiPara_vec[i].start, chaqiPara_vec[i].end);//特大桥插旗

            vector<Vector3d> tedaqiaobiaozhu;//特大桥标注
            tedaqiaobiaozhu = handongchaqi((chaqiPara_vec[i].start + chaqiPara_vec[i].end) / 2);
            if ((tedaqiaobiaozhu[2][0] * tedaqiaobiaozhu[1][1] - tedaqiaobiaozhu[2][1] * tedaqiaobiaozhu[1][0]) < 0)//垂线朝前进方向右边，将其修正为左边
            {
                tedaqiaobiaozhu[1][0] = -tedaqiaobiaozhu[1][0];
                tedaqiaobiaozhu[1][1] = -tedaqiaobiaozhu[1][1];
            }
            vector<Vector3d>tedaqiaobiaozhuEdge;
            Vector3d startEdge0, startEdge1;
            startEdge0[0] = tedaqiaobiaozhu[0][0];
            startEdge0[1] = tedaqiaobiaozhu[0][1];
            startEdge1[0] = tedaqiaobiaozhu[0][0] + 56 * tedaqiaobiaozhu[1][0];
            startEdge1[1] = tedaqiaobiaozhu[0][1] + 56 * tedaqiaobiaozhu[1][1];
            tedaqiaobiaozhuEdge.push_back(startEdge0);
            tedaqiaobiaozhuEdge.push_back(startEdge1);
            // 创建多段线数据
            DL_PolylineData plData2(tedaqiaobiaozhuEdge.size(), 0, 0, 0); // 5个顶点，不闭合
            // 写入多段线
            dxf.writePolyline(*dw, plData2, DL_Attributes("0", 7, -1, -1, "BYLAYER"));
            // 写入顶点
            for (int j = 0; j < tedaqiaobiaozhuEdge.size(); j++)
            {
                dxf.writeVertex(*dw, DL_VertexData(tedaqiaobiaozhuEdge[j][0] + mycloud->offset.x(), tedaqiaobiaozhuEdge[j][1] + mycloud->offset.y(), 0));
            }
            dxf.writePolylineEnd(*dw);
            double ipx = (tedaqiaobiaozhuEdge[0][0] + tedaqiaobiaozhuEdge[1][0]) / 2 + mycloud->offset.x();
            double ipy = (tedaqiaobiaozhuEdge[0][1] + tedaqiaobiaozhuEdge[1][1]) / 2 + mycloud->offset.y();
            double ipx1 = ipx - 1.375 * tedaqiaobiaozhu[2][0];
            double ipy1 = ipy - 1.375 * tedaqiaobiaozhu[2][1];
            double ipx2 = ipx + 6.875 * tedaqiaobiaozhu[2][0];
            double ipy2 = ipy + 6.875 * tedaqiaobiaozhu[2][1];


            Point1 P11(tedaqiaobiaozhuEdge[0][0] + mycloud->offset.x(), tedaqiaobiaozhuEdge[0][1] + mycloud->offset.y());
            Point1 P22(tedaqiaobiaozhuEdge[1][0] + mycloud->offset.x(), tedaqiaobiaozhuEdge[1][1] + mycloud->offset.y());
            double theta11 = calculateTangentAngle(P11.x, P11.y, P22.x, P22.y);
            dxf.writeText(*dw, DL_TextData(
                ipx1, ipy1, 0.0,
                ipx1, ipy1, 0,
                5.5, 0.8, 0, 1, 0, toDxfUnicodeEscape1(chaqiPara_vec[i].attribute).c_str()/*toDxfUnicodeEscape(u"特大桥").c_str()*/,
                std::string("STANDARD"), theta11),
                DL_Attributes("0", 7, -1, -1, "BYLAYER"));

            dxf.writeText(*dw, DL_TextData(
                ipx2, ipy2, 0.0,
                ipx2, ipy2, 0,
                5.5, 0.8, 0, 1, 0, toDxfUnicodeEscape(u"K").c_str() + QString::number(int((71600 + (chaqiPara_vec[i].start + chaqiPara_vec[i].end) / 2) / 1000)).toStdString() + "+" +
                QString::number(fmod((71600 + (chaqiPara_vec[i].start + chaqiPara_vec[i].end) / 2), 1000), 'f', 3).toStdString(),
                std::string("STANDARD"), theta11),
                DL_Attributes("0", 7, -1, -1, "BYLAYER"));

            ofstream out_tedaqiaochaqiPoints_raw("sort_tedaqiaochaqiPoints_raw.txt");
            for (int i = 0; i < tedaqiaochaqiPoints.size(); i++)
            {
                out_tedaqiaochaqiPoints_raw << setw(20) << setiosflags(ios::fixed) << setprecision(4) << tedaqiaochaqiPoints[i][0] << " "
                    << setw(20) << setiosflags(ios::fixed) << setprecision(4) << tedaqiaochaqiPoints[i][1] << endl;
            }
            out_tedaqiaochaqiPoints_raw.close();

            int num_tedaqiaochaqiPointsSize = tedaqiaochaqiPoints.size();
            vector<Vector3d> start_edge;
            vector<Vector3d> end_edge;
            start_edge.push_back(tedaqiaochaqiPoints[0]);
            start_edge.push_back(tedaqiaochaqiPoints[1]);
            end_edge.push_back(tedaqiaochaqiPoints[num_tedaqiaochaqiPointsSize - 2]);
            end_edge.push_back(tedaqiaochaqiPoints[num_tedaqiaochaqiPointsSize - 1]);
            vector<vector<Vector3d>> edge_lines;//四条特大桥边界线段
            edge_lines = calcuateBridgeEdges(start_edge, end_edge);//计算四条特大桥边界线段

            vector<Vector3d> sort_tedaqiaochaqiPoints;
            vector<Vector3d> sort_tedaqiaochaqiPoints_right;
            for (int i = 0; i < tedaqiaochaqiPoints.size(); i = i + 2)
            {
                sort_tedaqiaochaqiPoints.push_back(tedaqiaochaqiPoints[i]);
            }
            for (int i = 1; i < tedaqiaochaqiPoints.size(); i = i + 2)
            {
                sort_tedaqiaochaqiPoints_right.push_back(tedaqiaochaqiPoints[i]);
            }
            reverse(sort_tedaqiaochaqiPoints_right.begin(), sort_tedaqiaochaqiPoints_right.end());
            for (int i = 0; i < sort_tedaqiaochaqiPoints_right.size(); i = i + 1)
            {
                sort_tedaqiaochaqiPoints.push_back(sort_tedaqiaochaqiPoints_right[i]);
            }

            ofstream out_tedaqiaochaqiPoints("sort_tedaqiaochaqiPoints.txt");
            for (int i = 0; i < sort_tedaqiaochaqiPoints.size(); i++)
            {
                out_tedaqiaochaqiPoints << setw(20) << setiosflags(ios::fixed) << setprecision(4) << sort_tedaqiaochaqiPoints[i][0] << " "
                    << setw(20) << setiosflags(ios::fixed) << setprecision(4) << sort_tedaqiaochaqiPoints[i][1] << endl;
            }
            out_tedaqiaochaqiPoints.close();

            //大桥插旗轮廓
            DL_PolylineData empty_trapezoid(sort_tedaqiaochaqiPoints.size(), 0, 0, 1);
            dxf.writePolyline(*dw, empty_trapezoid, DL_Attributes("0", 7, -1, "BYLAYER", 1.0));
            for (int i = 0; i < sort_tedaqiaochaqiPoints.size(); i++)
            {
                dxf.writeVertex(*dw, DL_VertexData(sort_tedaqiaochaqiPoints[i][0] + mycloud->offset.x(), sort_tedaqiaochaqiPoints[i][1] + mycloud->offset.y(), 0));
            }
            dxf.writePolylineEnd(*dw);

            //大桥插旗填充           
            DL_HatchData hatchData(1, false, 10, 0.0, "ANSI31", 0.0, 0.0); // 1 个回路
            dxf.writeHatch1(*dw, hatchData, DL_Attributes("0", 7, -1, "BYLAYER", 1.0));
            DL_HatchLoopData loopData(sort_tedaqiaochaqiPoints.size()); // 4 条边
            dxf.writeHatchLoop1(*dw, loopData);
            for (int i = 0; i + 1 < sort_tedaqiaochaqiPoints.size(); i++)
            {
                dxf.writeHatchEdge(*dw, DL_HatchEdgeData(sort_tedaqiaochaqiPoints[i][0] + mycloud->offset.x(), sort_tedaqiaochaqiPoints[i][1] + mycloud->offset.y(),
                    sort_tedaqiaochaqiPoints[i + 1][0] + mycloud->offset.x(), sort_tedaqiaochaqiPoints[i + 1][1] + mycloud->offset.y()));   // 底边
            }

            int num1 = sort_tedaqiaochaqiPoints.size();
            dxf.writeHatchEdge(*dw, DL_HatchEdgeData(sort_tedaqiaochaqiPoints[num1 - 1][0] + mycloud->offset.x(), sort_tedaqiaochaqiPoints[num1 - 1][1] + mycloud->offset.y(),
                sort_tedaqiaochaqiPoints[0][0] + mycloud->offset.x(), sort_tedaqiaochaqiPoints[0][1] + mycloud->offset.y()));   // 左边
            // 结束回路
            dxf.writeHatchLoop2(*dw, loopData);
            // 结束 Hatch
            dxf.writeHatch2(*dw, hatchData, DL_Attributes("0", 7, -1, "BYLAYER", 1.0));

            //特大桥插旗四角线段绘制
            for (int i = 0; i < edge_lines.size(); i++)
            {
                // 创建多段线数据
                DL_PolylineData plData2(edge_lines[i].size(), 0, 0, 0); // 5个顶点，不闭合
                // 写入多段线
                dxf.writePolyline(*dw, plData2, DL_Attributes("0", 7, -1, -1, "BYLAYER"));
                // 写入顶点
                for (int j = 0; j < edge_lines[i].size(); j++)
                {
                    dxf.writeVertex(*dw, DL_VertexData(edge_lines[i][j][0] + mycloud->offset.x(), edge_lines[i][j][1] + mycloud->offset.y(), 0));
                }
                dxf.writePolylineEnd(*dw);
            }
        }
        if (chaqiPara_vec[i].start == chaqiPara_vec[i].end)
        {
            vector<Vector3d> handongchaqi1;//涵洞插旗
            handongchaqi1 = handongchaqi(chaqiPara_vec[i].start);//涵洞插旗 返回插旗点的坐标和切线(前进方向)以及切线的垂直方向


            vector<vector<Vector3d>> edge_lines_handong;//六条边界线段
            edge_lines_handong = calcuateHandongEdges(handongchaqi1);//六条涵洞边界线段(m涵)(倒吸虹)


            //涵洞插旗四角线段绘制

            for (int i = 0; i < edge_lines_handong.size(); i++)
            {
                // 创建多段线数据
                DL_PolylineData plData2(edge_lines_handong.size(), 0, 0, 0); // 5个顶点，不闭合
                // 写入多段线
                dxf.writePolyline(*dw, plData2, DL_Attributes("0", 220, -1, -1, "BYLAYER"));
                // 写入顶点
                for (int j = 0; j < edge_lines_handong[i].size(); j++)
                {
                    dxf.writeVertex(*dw, DL_VertexData(edge_lines_handong[i][j][0] + mycloud->offset.x(), edge_lines_handong[i][j][1] + mycloud->offset.y(), 0));
                }
                dxf.writePolylineEnd(*dw);
            }

            double ipx = (edge_lines_handong[5][0][0] + edge_lines_handong[5][1][0]) / 2 + mycloud->offset.x();
            double ipy = (edge_lines_handong[5][0][1] + edge_lines_handong[5][1][1]) / 2 + mycloud->offset.y();
            double ipx1 = ipx - 1.375 * handongchaqi1[2][0];
            double ipy1 = ipy - 1.375 * handongchaqi1[2][1];
            double ipx2 = ipx + 6.875 * handongchaqi1[2][0];
            double ipy2 = ipy + 6.875 * handongchaqi1[2][1];


            Point1 P1(edge_lines_handong[5][0][0] + mycloud->offset.x(), edge_lines_handong[5][0][1] + mycloud->offset.y());
            Point1 P2(edge_lines_handong[5][1][0] + mycloud->offset.x(), edge_lines_handong[5][1][1] + mycloud->offset.y());
            double theta1 = calculateTangentAngle(P1.x, P1.y, P2.x, P2.y);
            //std::cout << P1.x << " " << P1.y << " " << P2.x << " " << P2.y << std::endl;
            //std::cout << std::atan2(P2.y - P1.y, P2.x - P1.x) << std::endl;
            //std::cout << "theta1 :" << theta1 << std::endl;
            //theta1 = theta1 * 180 / PI;
            //std::cout << "theta1 :" << theta1 << std::endl;

            //std::cout << "ipx:" << ipx << std::endl;
            //std::cout << "ipy:" << ipy << std::endl;
            dxf.writeText(*dw, DL_TextData(
                ipx1, ipy1, 0.0,
                ipx1, ipy1, 0,
                5.5, 0.8, 0, 1, 0, toDxfUnicodeEscape1(chaqiPara_vec[i].attribute).c_str(),
                std::string("STANDARD"), theta1),
                DL_Attributes("0", 7, -1, -1, "BYLAYER"));
            dxf.writeText(*dw, DL_TextData(
                ipx2, ipy2, 0.0,
                ipx2, ipy2, 0,
                5.5, 0.8, 0, 1, 0, toDxfUnicodeEscape(u"+").c_str() + QString::number(fmod(chaqiPara_vec[i].start, 1000), 'f', 2).toStdString(),
                std::string("STANDARD"), theta1),
                DL_Attributes("0", 7, -1, -1, "BYLAYER"));

        }
    }

    dw->sectionEnd();
    dxf.writeObjects(*dw, "MY_OBJECTS");
    dxf.writeObjectsEnd(*dw);

    dw->dxfEOF();
    dw->close();
    delete dw;

    QMessageBox::information(nullptr,
        tr("Save Successful"),
        tr("DXF file has been saved to:\n%1").arg(fileName)
    );
}

void AlignmentOutput::inputStakePoint()//导入属性表
{
    //QString fileName = QFileDialog::getOpenFileName(
    //    this, tr("open"),         // 指定弹窗标题
    //    "./Data/",                        // 指定文件路径
    //    tr("*.txt"));                     // 指定读取的文件类型
    ////ui->stakePtFileAddress->setText(fileName);
    //QFile file(fileName);

    //if (!file.open(QIODevice::ReadOnly | QIODevice::Text))
    //{
    //    qDebug() << "Could not open file for reading";
    //    return;
    //}
    //ui->comboBox_2->clear();

    //// 创建QTextStream对象，关联它与文件
    //QTextStream in(&file);

    //// 读取文件内容
    //while (!in.atEnd())
    //{
    //    QString line = in.readLine();
    //    ui->comboBox_2->addItem(line);
    //}
    //file.close();

    MyCloud mycloud_c;
    QString fileName = QFileDialog::getOpenFileName(
        this, tr("open"),         // 指定弹窗标题
        "./Data/",                        // 指定文件路径
        tr("*.txt"));                     // 指定读取的文件类型

    if (fileName.isEmpty()) return;
    std::string f = fileName.toStdString();
    ifstream inf;     //用ifstream类定义输入对象
    string line, s;
    inf.open(f);  //注意输出流要先打开文件！！！

    chaqiPara chaqiPara_;

    while (getline(inf, line)) //获取一行内容
    {
        istringstream stream(line);
        istringstream stream_count(line);
        vector<double> p;
        int i_num = 0;
        vector<double> vec;
        Vector3d centerPt;
        Vector3d stakeId;

        int count = 0;
        while (stream_count >> s)
        {
            count++;
        }

        while (stream >> s)
        {
            if (count == 2)
            {
                i_num++;
                if (i_num == 1)
                {
                    double id = stod(s);
                    chaqiPara_.start = id;
                    chaqiPara_.end = id;
                }
                if (i_num == 2)
                {
                    chaqiPara_.attribute = s;
                }
            }
            else
            {
                i_num++;
                if (i_num == 1)
                {
                    double id = stod(s);
                    chaqiPara_.start = id;
                }
                if (i_num == 2)
                {
                    double id = stod(s);
                    chaqiPara_.end = id;
                }
                if (i_num == 3)
                {
                    chaqiPara_.attribute = s;
                }
            }
        }
        chaqiPara_vec.push_back(chaqiPara_);
    }
    inf.close();

    QMessageBox::information(nullptr,
        tr("插旗文件读入"),
        tr("插旗文件已读入！")
    );
}

void AlignmentOutput::deleteProperty()//删除属性
{
    this->disconnect(viewerEvent_callback);
    renderWidget_->toolManager->changeTool(DrawPolygonTool);
    viewerEvent_callback = connect(renderWidget_->toolDrawPolygon.get(), &ToolDrawPolygon::drawPolygonCallback, this, &AlignmentOutput::do_delete, Qt::UniqueConnection);
    selectedPolygon.clear();
}

void AlignmentOutput::do_delete(vector<Point>& polygon)
{
    this->selectedPolygon = polygon;
    polygonMode_delete();
}

void AlignmentOutput::clearProperty()//清空属性
{
    renderWidget_->removeAllShapes();
    for (int i = 0; i < label_vec.size(); i++)
    {
        label_vec[i].label->hide();
    }
    label_vec.clear();
    vec_dis_pro.clear();
}

bool inline isPointInPolygon(const Point& p, const vector<Point>& polygon) 
{
    int n = polygon.size();
    if (n < 3) return false; // 至少需要3个点才能构成多边形

    bool inside = false;

    // 遍历多边形的每条边
    for (int i = 0, j = n - 1; i < n; j = i++) {
        const Point& p1 = polygon[i];
        const Point& p2 = polygon[j];

        // 检查点是否在多边形的顶点上
        if ((p.x == p1.x && p.y == p1.y) || (p.x == p2.x && p.y == p2.y)) {
            return true;
        }

        // 检查点是否在边线上
        if (p1.y == p2.y) { // 边是水平的
            if (p.y == p1.y && p.x >= min(p1.x, p2.x) && p.x <= max(p1.x, p2.x)) {
                return true;
            }
        }
        else { // 边不是水平的
            if (p.y >= min(p1.y, p2.y) && p.y <= max(p1.y, p2.y)) {
                double xIntersect = (p.y - p1.y) * (p2.x - p1.x) / (p2.y - p1.y) + p1.x;
                if (p.x == xIntersect) { // 点在边上
                    return true;
                }
                if (p1.x == p2.x || p.x <= xIntersect) { // 垂直边或点在交点的左侧
                    if (p.y > min(p1.y, p2.y) && p.y < max(p1.y, p2.y)) {
                        inside = !inside;
                    }
                }
            }
        }
    }

    return inside;
}

void AlignmentOutput::polygonMode_delete()
{
    PointCloudT::Ptr pointsFORpolyline(new PointCloudT);
    for (int i = 0; i < vec_dis_pro.size(); i++)
    {
        PointT pt;
        pt.x = vec_dis_pro[i].pos[0];
        pt.y = vec_dis_pro[i].pos[1];
        pt.z = vec_dis_pro[i].pos[2];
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

    vector<Point> polygon;
    for (int i = 0; i < selectedPolygon.size(); i++)
    {
        Point p;
        p.x= selectedPolygon[i].x;
        p.y= selectedPolygon[i].y;
        polygon.push_back(p);

        PloyXarr[i] = selectedPolygon[i].x;
        PloyYarr[i] = selectedPolygon[i].y;
    }

    std::vector<bool> checkEveryPoint;
    checkEveryPoint.resize(cloudIn_Prj->points.size());

#pragma omp parallel for
    for (int i = 0; i < cloudIn_Prj->points.size(); i++)
    {
        Point p;
        p.x = cloudIn_Prj->points[i].x;
        p.y = cloudIn_Prj->points[i].y;

        //判断点是否在多边形内部
        checkEveryPoint[i] = isPointInPolygon(p, polygon);
            /*MyTool::inOrNot1n(selectedPolygon.size(), PloyXarr, PloyYarr, cloudIn_Prj->points[i].x, cloudIn_Prj->points[i].y)*/
    }

    vector<int> offsetIndices;
    for (int i = 0; i < checkEveryPoint.size(); i++)
    {
        bool ret = checkEveryPoint[i];
        if (true == ret)//表示在里面
        {
            offsetIndices.emplace_back(i);
        }
    }

    renderWidget_->removeAllShapes();

    for (int i = offsetIndices.size() - 1; i >= 0; i--)
    {
        label_vec[offsetIndices[i]].label->hide();
        label_vec.erase(label_vec.begin() + offsetIndices[i]);//删除Label数组
        vec_dis_pro.erase(vec_dis_pro.begin() + offsetIndices[i]);//删除属性里程数组
    }

    for (int i = 0; i < label_vec.size(); i++)
    {
        label_vec[i].label->show();
    }

    selectedPolygon.clear();

    renderWidget_->toolManager->changeTool(CameraTool);
}

void AlignmentOutput::updateRailwayAlignmentsExtractProgress(int p)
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

A_railwayAlignmentsParExtractProgress::A_railwayAlignmentsParExtractProgress(AlignmentOutput* AlignmentOutput)
{
    m_AlignmentOutput = AlignmentOutput;
    connect(m_AlignmentOutput, &AlignmentOutput::emitTrainPoints1, this, &A_railwayAlignmentsParExtractProgress::getTrainPoints);
}

void A_railwayAlignmentsParExtractProgress::run()
{
    startWork();
}

void A_railwayAlignmentsParExtractProgress::startWork()
{
    vector<vector<Vector3d>> segment_points = m_AlignmentOutput->segmentPoints(m_left_train_sample);
    m_AlignmentOutput->optimize(segment_points);
}

void A_railwayAlignmentsParExtractProgress::getTrainPoints(vector<Vector3d>& left_train_sample, vector<Vector3d>& right_train_sample)
{
    m_left_train_sample = left_train_sample;
    m_right_train_sample = right_train_sample;
}

A_ReRailwayAlignmentsParExtractProgress::A_ReRailwayAlignmentsParExtractProgress(AlignmentOutput* AlignmentOutput)
{
    m_AlignmentOutput = AlignmentOutput;
    connect(m_AlignmentOutput, &AlignmentOutput::emitTrainPoints1, this, &A_ReRailwayAlignmentsParExtractProgress::getTrainPoints);
    connect(m_AlignmentOutput, &AlignmentOutput::segmentsEndPointsIndex_, this, &A_ReRailwayAlignmentsParExtractProgress::getSegmentsEndPoints);
    connect(m_AlignmentOutput, &AlignmentOutput::stakeID_distance_, this, &A_ReRailwayAlignmentsParExtractProgress::getStakeIdDistance);
    connect(m_AlignmentOutput, &AlignmentOutput::emitVecR, this, &A_ReRailwayAlignmentsParExtractProgress::getVecR);
    connect(m_AlignmentOutput, &AlignmentOutput::emitReStartWork, this, &A_ReRailwayAlignmentsParExtractProgress::getReStartWork);
}

void A_ReRailwayAlignmentsParExtractProgress::run()
{
    startWork();
}

void A_ReRailwayAlignmentsParExtractProgress::startWork()
{
    vector<vector<Vector3d>> segment_points = m_AlignmentOutput->segmentPoints(m_left_train_sample);
    m_AlignmentOutput->optimize(segment_points);
}

void A_ReRailwayAlignmentsParExtractProgress::getTrainPoints(vector<Vector3d>& left_train_sample, vector<Vector3d>& right_train_sample)
{
    m_left_train_sample = left_train_sample;
    m_right_train_sample = right_train_sample;
}

void A_ReRailwayAlignmentsParExtractProgress::getSegmentsEndPoints(vector<vector<Vector3d>> segmentsEndPoints_1)
{
    m_segmentsEndPoints = segmentsEndPoints_1;
}

void A_ReRailwayAlignmentsParExtractProgress::getStakeIdDistance(vector<Vector3d> stakeIdDistance_1)
{
    m_stakeIdDistance = stakeIdDistance_1;
}

void A_ReRailwayAlignmentsParExtractProgress::getVecR(vector<double> vecR)
{
    m_AlignmentOutput->mvecR = vecR;
}

void A_ReRailwayAlignmentsParExtractProgress::getReStartWork(bool reStartWork)
{
    m_AlignmentOutput->reStartWork = reStartWork;
}

void AlignmentOutput::segmentCircle(vector<Vector3d>& points, vector<int>& flags, double dis, vector<int> flag_local)//圆弧线段分割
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
    cout << "->cloud->points.size():" <<dec<< cloud->points.size() << endl;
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
        cout << "(x - " << setiosflags(ios::fixed) << setprecision(4)<<  coefficient[0] << ")^2 + "
            << "(y - " << setiosflags(ios::fixed) << setprecision(4) << coefficient[1] << ")^2 = "
            << setiosflags(ios::fixed) << setprecision(4) << coefficient[2] << "^2"
            << endl;

        arc_alignments.push_back(coefficient[2]);

        if (coefficient[2] > 10000 || coefficient[2] < 200)//圆半径大于10000米则终止循环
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
            else
                flags[flag_local[i]] = -1;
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

void AlignmentOutput::segmentCircle_fixedR(vector<Vector3d>& points, vector<int>& flags, double dis, vector<int> flag_local,double R)//圆弧线段分割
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
    cout << "->cloud->points.size():" << dec << cloud->points.size() << endl;
    //------------------------------- 模型估计 -------------------------------
    int count = 0;
    int max_count = 1;
    while (count < max_count)
    {
        cout << "->progress..." << endl;
        typename pcl::SampleConsensusModel<PointT>::Ptr model(new FixedRadiusCircleModel<PointT>(cloud, R));
        pcl::RandomSampleConsensus<PointT> ransac(model);
        ransac.setDistanceThreshold(dis);
        ransac.setMaxIterations(10000);		//设置最大迭代次数
        ransac.computeModel();
       
        // 输出模型参数(x-x0)^2 + (y-y0)^2 = r^2;
        Eigen::VectorXf coefficient;
        ransac.getModelCoefficients(coefficient);
        cout << "(x - " << setiosflags(ios::fixed) << setprecision(4) << coefficient[0] << ")^2 + "
            << "(y - " << setiosflags(ios::fixed) << setprecision(4) << coefficient[1] << ")^2 = "
            << setiosflags(ios::fixed) << setprecision(4) << coefficient[2] << "^2"
            << endl;

        arc_alignments.push_back(coefficient[2]);

        if (coefficient[2] > 10000 || coefficient[2] < 200)//圆半径大于10000米则终止循环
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
            else
                flags[flag_local[i]] = -1;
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

void AlignmentOutput::segmentLine(vector<Vector3d>& points, vector<int>& flags, double dis, vector<int> flag_local)//直线段分割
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
        lines_coefficients.push_back(coefficient);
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



vector<double> AlignmentOutput::calculateCurve(vector<Vector3d> points, vector<int>& flags, int step)
{
    //vector<double> cur;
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
        cur[i]= c;
    }

    for (int i = 0; i < step; i++)
    {
        cur[i] = cur[step];
    }
    for (int i = points.size() - step; i < points.size(); i++)
    {
        int num = points.size() - step - 1;
        cur[i] = cur[num];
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
        out_cur << (sum / count) * 10000 << endl;
    }
    cur = cur_mean;
    out_cur.close();

    for (int i = 0; i < points.size(); i++)
    {
        //if (cur[i] < 0.0001)
        //if (cur[i] < 0.00030)
        if (cur[i]*10000 < 0.30)
            flags[i] = 1;
    }
   /* for (int i = 0; i < step; i++)
    {
        flags[i] = flags[step];
    }
    for (int i = points.size() - step; i < points.size(); i++)
    {
        flags[i] = flags[points.size() - step - 1];
    }*/
    return cur;
}

vector<double> AlignmentOutput::calculateGradient(vector<Vector3d> points, vector<int>& flags, int step)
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

inline vector<vector<double>> findPeaks(vector<double> arr, int size) {
    vector<vector<double>> peaks;
    vector<double> peak;
    if (size < 3) {
        // 数组太小，无法确定波峰
        return peaks;
    }


    for (int i = 10; i < size - 10; ++i) {
        peak.clear();
        // 检查当前点是否大于左右相邻点
        if (arr[i] > arr[i - 10] && arr[i] > arr[i + 10] && arr[i] > 0.00001) {
            peak.push_back(i);
            peak.push_back(arr[i]);
            peaks.push_back(peak);
        }
    }

    return peaks;
}


void AlignmentOutput::dbscanCluster(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud,
    float eps, int minPts,
    std::vector<pcl::PointIndices>& clusters) {
    // 创建KD树用于最近邻搜索
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(cloud);

    // 创建DBSCAN聚类对象
    pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
    ec.setClusterTolerance(eps);      // 设置邻域半径
    ec.setMinClusterSize(minPts);     // 设置最小聚类点数
    ec.setMaxClusterSize(cloud->size()); // 设置最大聚类点数
    ec.setSearchMethod(tree);         // 设置搜索方法
    ec.setInputCloud(cloud);          // 设置输入点云
    ec.extract(clusters);             // 执行聚类
}

void AlignmentOutput::reStartWorkIstrue()
{
    reStartWork = true;
}

vector<vector<Vector3d>> AlignmentOutput::segmentPoints(vector<Vector3d> points)
{
    //对应里程值数组也要发生对应变化
    double start_K = stakeID_distance[0][0];
    double start_H = stakeID_distance[0][1];
    stakeID_distance.clear();
    double dis = start_K * 1000 + start_H;

    Vector3d s;
    s[0] = start_K;
    s[1] = start_H;
    s[2] = 0;
    stakeID_distance.push_back(s);
    for (int i = 1; i < points.size(); i++)
    {
        dis = dis + 1;
        s[0] = int(dis / 1000);
        s[1] = fmod(dis, 1000);
        s[2] = 0;
        stakeID_distance.push_back(s);
    }

    points_segments.clear();
    lines_points.clear();
    railwayAlignmentsName.clear();
    K_Dis.clear();
    arc_alignments.clear();
    lines_coefficients.clear();

    vector<int> flags_;
    vector<int> flags_k;
   
    vector<double> cur_k;
    flags_.resize(points.size());
    cur.resize(points.size());
    cur = calculateCurve(points, flags_, 100);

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
    cur_k = calculateGradient(cur_points, flags_k, 50);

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
    if (line_spiral_point.size() > 10)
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
        segmentCircle(line_spiral_points[i], flags_, 0.1, flags_local[i]);//JTX
        //segmentCircle(line_spiral_points[i], flags_, 0.02, flags_local[i]);//QZX

        //segmentCircle(line_spiral_points[i], flags_, 0.01, flags_local[i]);//铁2

        //if (reStartWork == false)
            //segmentCircle(line_spiral_points[i], flags_, 0.01, flags_local[i]);
        //if (reStartWork == true)
            //segmentCircle_fixedR(line_spiral_points[i], flags_, 0.01, flags_local[i], mvecR[i]);
        
        ofstream out_line_spiral_points("out_segmentCircle_points" + std::to_string(i) + ".txt");
        for (int j = 0; j < line_spiral_points[i].size(); j++)
        {
            out_line_spiral_points << setiosflags(ios::fixed) << setprecision(4) << line_spiral_points[i][j][0] << " " << setiosflags(ios::fixed) << setprecision(4) << line_spiral_points[i][j][1] << " " << setiosflags(ios::fixed) << setprecision(4) << line_spiral_points[i][j][2] << endl;
        }
        out_line_spiral_points.close();

        ofstream out_line_spiral_points_inline("out_segmentCircle_points_inline" + std::to_string(i) + ".txt");
        for (int j = 0; j < line_spiral_points[i].size(); j++)
        {
            if (flags_[flags_local[i][j]] == 1)
                out_line_spiral_points_inline << setiosflags(ios::fixed) << setprecision(4) << line_spiral_points[i][j][0] << " " << setiosflags(ios::fixed) << setprecision(4) << line_spiral_points[i][j][1] << " " << setiosflags(ios::fixed) << setprecision(4) << line_spiral_points[i][j][2] << endl;
        }
        out_line_spiral_points_inline.close();
    }

    line_spiral_points.clear();
    flags_local.clear();
    line_spiral_point.clear();
    flag_local.clear();

    ofstream out_flags2("flags_2.txt");
    for (int i = 0; i < flags_.size(); i++)
    {
        out_flags2 << flags_[i] << endl;
    }
    out_flags2.close();

    if (flags_[0]!=1)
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
        if (flags_[i] !=1)
        {
            point[0] = points[i][0];
            point[1] = points[i][1];
            point[2] = points[i][2];
            flag = i;//在原始点云中的index
            line_spiral_point.push_back(point);
            flag_local.push_back(flag);
        }
        if (flags_[i] == 1 && flags_[i] != flags_[i - 1] && line_spiral_point.size() > 0)
        {
            line_spiral_points.push_back(line_spiral_point);
            flags_local.push_back(flag_local);
            flag_local.clear();
            line_spiral_point.clear();
        }
    }
    if (line_spiral_point.size() > 10)
    {
        line_spiral_points.push_back(line_spiral_point);
        flags_local.push_back(flag_local);
    }
    std::cout << "line_spiral_points.size():" << line_spiral_points.size() << std::endl;
    for (int i = 0; i < line_spiral_points.size(); i++)
    {
        segmentLine(line_spiral_points[i], flags_, 0.15, flags_local[i]);//JTX
        //segmentLine(line_spiral_points[i], flags_, 0.1, flags_local[i]);//QZX
        
        //segmentLine(line_spiral_points[i], flags_, 0.01, flags_local[i]);//铁2

        ofstream out_line_spiral_points("out_line_spiral_points"+ std::to_string(i)+".txt");
        for (int j = 0; j < line_spiral_points[i].size(); j++)
        {
            out_line_spiral_points << setiosflags(ios::fixed) << setprecision(4) << line_spiral_points[i][j][0] <<" "<< setiosflags(ios::fixed) << setprecision(4) << line_spiral_points[i][j][1]<<" "<< setiosflags(ios::fixed) << setprecision(4) << line_spiral_points[i][j][2]<< endl;
        }
        out_line_spiral_points.close();

        ofstream out_line_spiral_points_inline("out_line_spiral_points_inline" + std::to_string(i) + ".txt");
        for (int j = 0; j < line_spiral_points[i].size(); j++)
        {
            if (flags_[flags_local[i][j]] == 2)
                out_line_spiral_points_inline << setiosflags(ios::fixed) << setprecision(4) << line_spiral_points[i][j][0] << " " << setiosflags(ios::fixed) << setprecision(4) << line_spiral_points[i][j][1] << " " << setiosflags(ios::fixed) << setprecision(4) << line_spiral_points[i][j][2] << endl;
        }
        out_line_spiral_points_inline.close();
    }

    for (int i = 0; i < flags_.size(); i++)
    {
        if (flags_[i] == -1)
        {
            flags_[i] = 0;
        }
    }

    vector<Vector3d> points_segment;//生成点链段，作为拟合的输入
    vector<int> flag_k_dis;//记录各线形分段处的点号
    points_segment.push_back(points[0]);
    flag_k_dis.push_back(0);
    for (long i = 1; i < points.size(); i++)
    {
        /* qDebug() << "flag[i]:" << flags_[i] << endl;*/
        if (flags_[i] != flags_[i - 1] && points_segment.size() > 10)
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
            points_segment.push_back(points[i-1]);
        }
        points_segment.push_back(points[i]);
    }

    if (points_segment.size() > 10)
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
    else
    {
        int num = flag_k_dis.size();
        if (flag_k_dis[num - 1] != (points.size() - 1))
        {
            flag_k_dis[num - 1] = (points.size() - 1);
        }

        int  points_segments_num = points_segments.size();

        for (int i = 0; i < points_segment.size(); i++)
        {
            points_segments[points_segments_num - 1].push_back(points_segment[i]);
        }
    }

    for (int i = 0; i < flag_k_dis.size(); i++)
    {
        Vector3d segment_pt_cur;
        segment_pt_cur[0] = flag_k_dis[i];
        segment_pt_cur[1] = cur[flag_k_dis[i]];
        segment_pt_cur[2] = 0;
        segment_pts_cur.push_back(segment_pt_cur);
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

        vector<Vector3d> line_points;
        if (railwayAlignmentsName[i] == "line")//保存直线段端点，用于后续绘制直线段交点
        {
            Vector3d startPt,endPt;
            startPt = points_segments[i][0];
            endPt = points_segments[i][i_num - 1];
            line_points.push_back(startPt);
            line_points.push_back(endPt);
            lines_points.push_back(line_points);
            lines_points_stakeID.push_back(K_Dis[i]);//存储直线段端点里程
        }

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
    reStartWork = false;
    return points_segments;
}

vector<Vector3d> AlignmentOutput::optimize(vector<vector<Vector3d>> points_segments)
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
        solvepara.solveUByFixedPara(u_medi, greek_medi, greek_v_medi, points_segments, u_rst, output_rmse);
        u_medi = u_rst;
    }

    end = clock();
    std::cout << endl << "Total time:" << (double)(end - start) / CLOCKS_PER_SEC << "s" << endl; //s为单位

    Display display;
    const string output_shape = "curve_vec_100.shp";
    display.generateShapeByGreek(output_shape, u_medi, greek_medi, greek_v_rst, start_points, mean_coor, optimize_points,segment_optimize_points);

    alignments_name_length_vec.clear();
    ofstream out_txt_file;
    out_txt_file.open("railwayAlignmentPar.txt", ios::out | ios::trunc);
    for (int i = 0; i < u_medi.size(); i++)
    {
        alignments_name_length a_name_length;
        a_name_length.alignments_name = railwayAlignmentsName[i];
        a_name_length.length = u_medi[i].back();//(K_Dis[i][1][0]*1000+ K_Dis[i][1][1])- (K_Dis[i][0][0] * 1000 + K_Dis[i][0][1]);
        alignments_name_length_vec.push_back(a_name_length);//记录曲线名称及长度

        out_txt_file << "K" << setiosflags(ios::fixed) << setprecision(0) << K_Dis[i][0][0] << "+" << setiosflags(ios::fixed) << setprecision(2) << K_Dis[i][0][1] << ","
            << "K" << setiosflags(ios::fixed) << setprecision(0) << K_Dis[i][1][0] << "+" << setiosflags(ios::fixed) << setprecision(2) << K_Dis[i][1][1] << ","
            << setiosflags(ios::fixed) << setprecision(6) << greek_medi[i][0] << "," << setiosflags(ios::fixed) << setprecision(6) << greek_medi[i][1] << ","
            << setiosflags(ios::fixed) << setprecision(6) << greek_medi[i][2] << "," << railwayAlignmentsName[i] << "," << output_rmse[i] << endl;
    }
    out_txt_file.close();

    for (int i = 0; i < alignments_name_length_vec.size(); i++)
    {
        if (alignments_name_length_vec[i].alignments_name == "spiral"&& alignments_name_length_vec[i-1].alignments_name == "line")
        {
            double lo1 = alignments_name_length_vec[i].length;
            double lo2 = alignments_name_length_vec[i+2].length;
            alignments_name_length_vec[i].length = (lo1+lo2) / 2;
            alignments_name_length_vec[i+2].length = (lo1 + lo2) / 2;
        }
    }

    for (int i = 0; i < segment_optimize_points.size(); i++)
    {
        ofstream output_points_txt;
        output_points_txt.open("geometric_output_points" + to_string(i) + ".txt", ios::out | ios::trunc);
        for (int j = 0; j < segment_optimize_points[i].size(); j++)
        {
            output_points_txt
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << segment_optimize_points[i][j][0] + mycloud->offset.x() << " "
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << segment_optimize_points[i][j][1] + mycloud->offset.y() << " "
                << setw(20) << setiosflags(ios::fixed) << setprecision(4) << segment_optimize_points[i][j][2] + mycloud->offset.z() << " "
                << endl;
        }
        output_points_txt.close();
    }

    std::cout << endl << "process complete" << endl;
    return optimize_points;
}

void AlignmentOutput::insertLinePoints(pcl::PointCloud<pcl::PointXYZ>& cloud_, float step_k)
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

vector<Vector3d> AlignmentOutput::tedaqiaochaqi_line(Point1 startPt, Point1 endPt)//特大桥插旗_直线部分采样
{
    vector<Vector3d> tedaqiaochaqi_line_points;
    Point1 line_direction;
    line_direction.x = (endPt.x - startPt.x) / distance(startPt, endPt);
    line_direction.y = (endPt.y - startPt.y) / distance(startPt, endPt);
    Point1 line_direction_chuizhi;
    line_direction_chuizhi.x = -line_direction.y;
    line_direction_chuizhi.y = line_direction.x;
    if ((line_direction.x * line_direction_chuizhi.y - line_direction.y * line_direction_chuizhi.x) > 0)//统一以线路左边为准
    {
        line_direction_chuizhi.x = -line_direction_chuizhi.x;
        line_direction_chuizhi.y = -line_direction_chuizhi.y;
    }

    Vector3d p_left;
    p_left[0] = startPt.x + 4.25 * line_direction_chuizhi.x;
    p_left[1] = startPt.y + 4.25 * line_direction_chuizhi.y;
    tedaqiaochaqi_line_points.push_back(p_left);
    Vector3d p_right;
    p_right[0] = startPt.x - 4.25 * line_direction_chuizhi.x;
    p_right[1] = startPt.y - 4.25 * line_direction_chuizhi.y;
    tedaqiaochaqi_line_points.push_back(p_right);

    p_left[0] = endPt.x + 4.25 * line_direction_chuizhi.x;
    p_left[1] = endPt.y + 4.25 * line_direction_chuizhi.y;
    tedaqiaochaqi_line_points.push_back(p_left);
    p_right[0] = endPt.x - 4.25 * line_direction_chuizhi.x;
    p_right[1] = endPt.y - 4.25 * line_direction_chuizhi.y;
    tedaqiaochaqi_line_points.push_back(p_right);
    return tedaqiaochaqi_line_points;
}

vector<Vector3d> AlignmentOutput::line_sample(Point1 startPt, Point1 endPt,double dis)//直线采样
{
    vector<Vector3d> tedaqiaochaqi_line_points;
    Point1 line_direction;
    line_direction.x = (endPt.x - startPt.x) / distance(startPt, endPt);
    line_direction.y = (endPt.y - startPt.y) / distance(startPt, endPt);
    int count = 1;

    Vector3d startPt_;
    startPt_[0] = startPt.x;
    startPt_[1] = startPt.y;
    startPt_[2] = 0;
    tedaqiaochaqi_line_points.push_back(startPt_);
    while (count * dis < distance(startPt, endPt))
    {
        Vector3d p;
        p[0] = startPt.x + count * dis * line_direction.x;
        p[1] = startPt.y + count * dis * line_direction.y;
        p[2] = 0;
        tedaqiaochaqi_line_points.push_back(p);
        count++;
    }
    Vector3d endPt_;
    endPt_[0] = endPt.x;
    endPt_[1] = endPt.y;
    endPt_[2] = 0;
    tedaqiaochaqi_line_points.push_back(endPt_);
    return tedaqiaochaqi_line_points;
}

vector<Vector3d> AlignmentOutput::tedaqiaochaqi_arc(Point1 startPt, Point1 endPt, int flag)//特大桥插旗_圆弧部分采样
{
    vector<Vector3d> tedaqiaochaqi_arc_points;
    double R = vec_alignmentElements[flag].R;
    /***********************************************************计算前后切线长和圆弧长****************************************************************/
      // 计算几何参数

    Point1 P1(vec_alignmentElements[flag-2].startPt.x, vec_alignmentElements[flag - 2].startPt.y);      // 第一直线起点
    Point1 PI1(vec_alignmentElements[flag].intersection[0], vec_alignmentElements[flag].intersection[1]);    // 交点（IP）
    Point1 P2(vec_alignmentElements[flag+2].endPt.x, vec_alignmentElements[flag+2].endPt.y);  // 第二直线终点
    Point1 entryDir = { (PI1.x - P1.x) / distance(P1,PI1), (PI1.y - P1.y) / distance(P1,PI1) };//前切线方向单位向量
    Point entryDir_chuzhi(-entryDir.y, entryDir.x);

    Point1 exitDir = { (P2.x - PI1.x) / distance(PI1,P2), (P2.y - PI1.y) / distance(PI1,P2) };//后切线方向单位向量
    Point1 exitDir_chuzhi(-exitDir.y, exitDir.x);

    double delta = acos(entryDir.x * exitDir.x + entryDir.y * exitDir.y);
    if (entryDir.x * exitDir.y - entryDir.y * exitDir.x < 0) delta = -delta;

    double T1 = (R)*tan(abs(delta) / 2);

    double T2 = (R)*tan(abs(delta) / 2);

    double theta1 = calculateTangentAngle(P1.x, P1.y, PI1.x, PI1.y);
    double theta2 = calculateTangentAngle(PI1.x, PI1.y, P2.x, P2.y);

    Point1 PZY(vec_alignmentElements[flag].startPt.x, vec_alignmentElements[flag].startPt.y);

    Point1 PYZ(vec_alignmentElements[flag].endPt.x, vec_alignmentElements[flag].endPt.y);

    double x1 = PZY.x, y1 = PZY.y;//起点
    double x3 = PYZ.x, y3 = PYZ.y;//终点
    double x_m = (x1 + x3) / 2, y_m = (y1 + y3) / 2;
    double d = sqrt((x1 - x3) * (x1 - x3) + (y1 - y3) * (y1 - y3));
    double Le = sqrt(R * R - (d / 2) * (d / 2));

    Point1 p1_p3(x3 - x1, y3 - y1);
    Point1 p1_p3_nor(-p1_p3.y, p1_p3.x);

    if ((entryDir.x * p1_p3_nor.x + entryDir.y * p1_p3_nor.y) > 0)
    {
        p1_p3_nor.x = (-p1_p3_nor.x);
        p1_p3_nor.y = (-p1_p3_nor.y);
        //p1_p3_nor=p1_p3_nor(, -p1_p3_nor.y());
    }//保证偏向 和切线 钝角
    Point1 p1_p3_nor_1;
    p1_p3_nor_1.x = (p1_p3_nor.x / sqrt(p1_p3_nor.x * p1_p3_nor.x + p1_p3_nor.y * p1_p3_nor.y));
    p1_p3_nor_1.y = (p1_p3_nor.y / sqrt(p1_p3_nor.x * p1_p3_nor.x + p1_p3_nor.y * p1_p3_nor.y));

    double cx, cy;//圆心
    double r = R;
    cx = x_m + p1_p3_nor_1.x * Le;
    cy = y_m + p1_p3_nor_1.y * Le;

    Point1 s_c;
    Point1 e_c;
    s_c.x = (cx - PZY.x);
    s_c.y = (cy - PZY.y);
    e_c.x = (cx - PYZ.x);
    e_c.y = (cy - PYZ.y);
    double sc = sqrt(s_c.x * s_c.x + s_c.y * s_c.y);
    double ec = sqrt(e_c.x * e_c.x + e_c.y * e_c.y);

    if ((entryDir.x * p1_p3_nor.y - p1_p3_nor.x * entryDir.y) > 0)//标注向线路右边延申
    {
        s_c.x = (-s_c.x / sc);
        s_c.y = (-s_c.y / sc);
        e_c.x = (-e_c.x / ec);
        e_c.y = (-e_c.y / ec);
    }
    else
    {
        s_c.x = (s_c.x / sc);
        s_c.y = (s_c.y / sc);
        e_c.x = (e_c.x / ec);
        e_c.y = (e_c.y / ec);
    }

    //计算圆弧起始角和终止角 (弧度) 函数绘制是逆时针方向 但实际线路可能是顺序针，要注意调整
    double endAngle = 0;
    double startAngle = 0;
    bool isCCW = false;
    if ((entryDir.x * p1_p3.y - p1_p3.x * entryDir.y) < 0)//右偏.顺时针，要颠倒起始角度
    {
        endAngle = std::atan2(y1 - cy, x1 - cx) * 180.0 / M_PI;
        startAngle = std::atan2(y3 - cy, x3 - cx) * 180.0 / M_PI;
        isCCW = false;
    }
    if ((entryDir.x * p1_p3.y - p1_p3.x * entryDir.y) > 0)//左偏，逆时针
    {
        startAngle = std::atan2(y1 - cy, x1 - cx) * 180.0 / M_PI;
        endAngle = std::atan2(y3 - cy, x3 - cx) * 180.0 / M_PI;
        isCCW = true;
    }
    double arc_length = r * abs(std::atan2(startPt.y - cy, startPt.x - cx) - std::atan2(endPt.y - cy, endPt.x - cx));//圆弧长度

    for (double i = 0; i < arc_length; i = i + 5)
    {
        double theta0 = atan2(startPt.y - cy, startPt.x - cx);
        double theta = theta0 + (isCCW ? 1 : -1) * i / R;
        Point1 p;
        p.x = (cx + R * cos(theta));
        p.y = (cy + R * sin(theta));

        Vector3d qiexian_chuixian;
        qiexian_chuixian[0] = (cx - p.x) / sqrt((cx - p.x) * (cx - p.x) + (cy - p.y) * (cy - p.y));
        qiexian_chuixian[1] = (cy - p.y) / sqrt((cx - p.x) * (cx - p.x) + (cy - p.y) * (cy - p.y));
        qiexian_chuixian[2] = 0;
        if ((entryDir.x * qiexian_chuixian[1] - qiexian_chuixian[0] * entryDir.y) > 0)//以左边为标准，与直线段部分采样保持一致
        {
            qiexian_chuixian[0] = -qiexian_chuixian[0];
            qiexian_chuixian[1] = -qiexian_chuixian[1];
        }

        Vector3d p_left;
        p_left[0] = p.x + 4.25 * qiexian_chuixian[0];
        p_left[1] = p.y + 4.25 * qiexian_chuixian[1];
        tedaqiaochaqi_arc_points.push_back(p_left);
        Vector3d p_right;
        p_right[0] = p.x - 4.25 * qiexian_chuixian[0];
        p_right[1] = p.y - 4.25 * qiexian_chuixian[1];;
        tedaqiaochaqi_arc_points.push_back(p_right);
    }

    return tedaqiaochaqi_arc_points;
}

vector<Vector3d> AlignmentOutput::arc_sample(Point1 startPt, Point1 endPt, Point1 cen, double arc_length, double R, bool isCCW, double dis)//圆弧部分采样
{
    vector<Vector3d> tedaqiaochaqi_arc_points;
    double cx = cen.x;
    double cy = cen.y;

    //std::cout << isCCW << std::endl;
    for (double i = 0; i < arc_length; i = i + dis)
    {
        double theta0 = atan2(startPt.y - cy, startPt.x - cx);
        double theta = theta0 + (isCCW ? 1 : -1) * i / R;
        Vector3d  p;
        p[0] = (cx + R * cos(theta));
        p[1] = (cy + R * sin(theta));
        p[2] = 0;
        tedaqiaochaqi_arc_points.push_back(p);
    }
    Vector3d  endPt_;
    endPt_[0] = endPt.x;
    endPt_[1] = endPt.y;
    endPt_[2] = 0;
    return tedaqiaochaqi_arc_points;
}

vector<Vector3d> AlignmentOutput::tedaqiaochaqi_spiral_en(Point1 startPt, double length, int flag)//特大桥插旗_入缓和曲线部分采样
{
    vector<Vector3d> tedaqiaochaqi_spiral_en_points;
    // 2. 入口缓和曲线（Fresnel积分精确计算）
    double R1 = vec_alignmentElements[flag+1].R;
    double lo1 = vec_alignmentElements[flag].length;
    

    double A11 = sqrt(R1 * lo1);
    bool dir = false;
    Point1 forward_dir;
    Point1 entryDir;

    forward_dir.x = (vec_alignmentElements[flag].endPt.x - vec_alignmentElements[flag-1].startPt.x) / distance(vec_alignmentElements[flag].endPt, vec_alignmentElements[flag-1].startPt);
    forward_dir.y = (vec_alignmentElements[flag].endPt.y - vec_alignmentElements[flag-1].startPt.y) / distance(vec_alignmentElements[flag].endPt, vec_alignmentElements[flag-1].startPt);
    entryDir.x = (vec_alignmentElements[flag - 1].endPt.x - vec_alignmentElements[flag - 1].startPt.x) / distance(vec_alignmentElements[flag - 1].endPt, vec_alignmentElements[flag - 1].startPt);
    entryDir.y = (vec_alignmentElements[flag - 1].endPt.y - vec_alignmentElements[flag - 1].startPt.y) / distance(vec_alignmentElements[flag - 1].endPt, vec_alignmentElements[flag - 1].startPt);

    if ((entryDir.x * forward_dir.y - forward_dir.x * entryDir.y) < 0)
        dir = false;
    if ((entryDir.x * forward_dir.y - forward_dir.x * entryDir.y) > 0)
        dir = true;

    double dir_sign = dir ? 1.0 : -1.0; // 方向系数

    double dis = 0;

    if (lo1 > length)
        lo1 = length;
    while (1)
    {
        if (dis > lo1)
            break;
        double l = dis;
        double x = l - pow(l, 5) / (40 * pow(A11, 4));
        double y = dir_sign * (pow(l, 3) / (6 * A11 * A11) - pow(l, 7) / (336 * pow(A11, 6)));
        /*}*/
        // 坐标变换
        Point1 p;
        p.x = startPt.x + x * entryDir.x - y * entryDir.y;
        p.y = startPt.y + x * entryDir.y + y * entryDir.x;

        double l_1 = dis + 0.1;
        double x_1 = l_1 - pow(l_1, 5) / (40 * pow(A11, 4));
        double y_1 = dir_sign * (pow(l_1, 3) / (6 * A11 * A11) - pow(l_1, 7) / (336 * pow(A11, 6)));
        /*}*/

        // 坐标变换
        Point1 p1;
        p1.x = startPt.x + x_1 * entryDir.x - y_1 * entryDir.y;
        p1.y = startPt.y + x_1 * entryDir.y + y_1 * entryDir.x;

        Vector3d qiexian;
        qiexian[0] = (p1.x - p.x) / distance(p1, p);
        qiexian[1] = (p1.y - p.y) / distance(p1, p);
        qiexian[2] = 0;

        Vector3d qiexian_chuixian;
        qiexian_chuixian[0] = -qiexian[1];
        qiexian_chuixian[1] = qiexian[0];

        if ((entryDir.x * qiexian_chuixian[1] - qiexian_chuixian[0] * entryDir.y) > 0)
        {
            qiexian_chuixian[0] = -qiexian_chuixian[0];
            qiexian_chuixian[1] = -qiexian_chuixian[1];
        }

        Vector3d qiexian__chuixian_right;
        qiexian__chuixian_right[0] = p.x + qiexian_chuixian[0] * 4.25;
        qiexian__chuixian_right[1] = p.y + qiexian_chuixian[1] * 4.25;
        tedaqiaochaqi_spiral_en_points.push_back(qiexian__chuixian_right);

        Vector3d qiexian__chuixian_left;
        qiexian__chuixian_left[0] = p.x - qiexian_chuixian[0] * 4.25;
        qiexian__chuixian_left[1] = p.y - qiexian_chuixian[1] * 4.25;
        tedaqiaochaqi_spiral_en_points.push_back(qiexian__chuixian_left);

        dis += 5;
    }

    return tedaqiaochaqi_spiral_en_points;
}

vector<Vector3d> AlignmentOutput::spiral_en_sample(Point1 startPt, double lo1, double R1, Point1  entryDir,bool dir_sign,double dis_)//入缓和曲线部分采样
{
    vector<Vector3d> tedaqiaochaqi_spiral_en_points;
    // 2. 入口缓和曲线（Fresnel积分精确计算）
    double A11 = sqrt(R1 * lo1);
    double dis = 0;

    double dir = dir_sign ? 1.0 : -1.0; // 方向系数
    //cout << dir << endl;
    while (1)
    {
        if (dis > lo1)
            break;
        double l = dis;
        double x = l - pow(l, 5) / (40 * pow(A11, 4));
        double y = dir * (pow(l, 3) / (6 * A11 * A11) - pow(l, 7) / (336 * pow(A11, 6)));
        /*}*/
        // 坐标变换
        Vector3d p;
        p[0] = startPt.x + x * entryDir.x - y * entryDir.y;
        p[1] = startPt.y + x * entryDir.y + y * entryDir.x;

        tedaqiaochaqi_spiral_en_points.push_back(p);
        dis += dis_;
    }
    return tedaqiaochaqi_spiral_en_points;
}

vector<Vector3d> AlignmentOutput::tedaqiaochaqi_spiral_ex(Point1 startPt,double length,int flag)//特大桥插旗_出缓和曲线部分采样
{
    vector<Vector3d> tedaqiaochaqi_spiral_ex_points;
    double R = vec_alignmentElements[flag - 1].R;

    double lo2 = vec_alignmentElements[flag].length;
    /*if (lo2 > length)
        lo2 = length;*/

    Point1 exitDir_fu;
    exitDir_fu.x = (vec_alignmentElements[flag + 1].startPt.x - vec_alignmentElements[flag + 1].endPt.x) / distance(vec_alignmentElements[flag + 1].endPt, vec_alignmentElements[flag + 1].startPt);
    exitDir_fu.y = (vec_alignmentElements[flag + 1].startPt.y - vec_alignmentElements[flag + 1].endPt.y) / distance(vec_alignmentElements[flag + 1].endPt, vec_alignmentElements[flag + 1].startPt);
    double A2 = sqrt(R * lo2);

    bool dir2 = false;
    Point1 forward_dir2;
    forward_dir2.x = (vec_alignmentElements[flag].startPt.x - vec_alignmentElements[flag + 1].endPt.x) / distance(vec_alignmentElements[flag].startPt, vec_alignmentElements[flag + 1].endPt);
    forward_dir2.y = (vec_alignmentElements[flag].startPt.y - vec_alignmentElements[flag + 1].endPt.y) / distance(vec_alignmentElements[flag].startPt, vec_alignmentElements[flag + 1].endPt);
    if ((exitDir_fu.x * forward_dir2.y - forward_dir2.x * exitDir_fu.y) < 0)
        dir2 = false;
    if ((exitDir_fu.x * forward_dir2.y - forward_dir2.x * exitDir_fu.y) > 0)
        dir2 = true;

    double dir_sign = dir2 ? 1.0 : -1.0; // 方向系数

    double dis = lo2- length;

    while (1)
    {
        if (dis > lo2)
            break;
        double l = dis;
        double x = l - pow(l, 5) / (40 * pow(A2, 4));
        double y = dir_sign * (pow(l, 3) / (6 * A2 * A2) - pow(l, 7) / (336 * pow(A2, 6)));
        /*}*/
        // 坐标变换
        Point1 p;
        p.x = startPt.x + x * exitDir_fu.x - y * exitDir_fu.y;
        p.y = startPt.y + x * exitDir_fu.y + y * exitDir_fu.x;

        double l_1 = dis + 0.1;
        double x_1 = l_1 - pow(l_1, 5) / (40 * pow(A2, 4));
        double y_1 = dir_sign * (pow(l_1, 3) / (6 * A2 * A2) - pow(l_1, 7) / (336 * pow(A2, 6)));
        /*}*/

        // 坐标变换
        Point1 p1;
        p1.x = startPt.x + x_1 * exitDir_fu.x - y_1 * exitDir_fu.y;
        p1.y = startPt.y + x_1 * exitDir_fu.y + y_1 * exitDir_fu.x;

        Vector3d qiexian;
        qiexian[0] = (p1.x - p.x) / distance(p1, p);
        qiexian[1] = (p1.y - p.y) / distance(p1, p);
        qiexian[2] = 0;

        Vector3d qiexian_chuixian;
        qiexian_chuixian[0] = -qiexian[1];
        qiexian_chuixian[1] = qiexian[0];

        if ((exitDir_fu.x * qiexian_chuixian[1] - qiexian_chuixian[0] * exitDir_fu.y) > 0)
        {
            qiexian_chuixian[0] = -qiexian_chuixian[0];
            qiexian_chuixian[1] = -qiexian_chuixian[1];
        }

        Vector3d qiexian__chuixian_right;
        qiexian__chuixian_right[0] = p.x + qiexian_chuixian[0] * 4.25;
        qiexian__chuixian_right[1] = p.y + qiexian_chuixian[1] * 4.25;
        tedaqiaochaqi_spiral_ex_points.push_back(qiexian__chuixian_right);

        Vector3d qiexian__chuixian_left;
        qiexian__chuixian_left[0] = p.x - qiexian_chuixian[0] * 4.25;
        qiexian__chuixian_left[1] = p.y - qiexian_chuixian[1] * 4.25;
        tedaqiaochaqi_spiral_ex_points.push_back(qiexian__chuixian_left);

        dis += 5;
    }
    std::reverse(tedaqiaochaqi_spiral_ex_points.begin(), tedaqiaochaqi_spiral_ex_points.end());
    return tedaqiaochaqi_spiral_ex_points;
}

vector<Vector3d> AlignmentOutput::spiral_ex_sample(Point1 startPt, double lo2, double R, Point1  entryDir, bool dir_sign, double dis_)//出缓和曲线部分采样
{
    vector<Vector3d> tedaqiaochaqi_spiral_ex_points;
    tedaqiaochaqi_spiral_ex_points = spiral_en_sample(startPt,lo2, R, entryDir,dir_sign,dis_);
    std::reverse(tedaqiaochaqi_spiral_ex_points.begin(), tedaqiaochaqi_spiral_ex_points.end());
    return tedaqiaochaqi_spiral_ex_points;
}

vector<Vector3d> AlignmentOutput::tedaqiaochaqi(double start, double end)//特大桥插旗
{
    vector<Vector3d> tedaqiaochaqi_points;
    double sum_dis_start = 0;
    double sum_dis_end = 0;
    int flag_start = 0;//标记插旗起点在哪个线形区间内
    int flag_end = 0;//标记插旗终点在哪个线形区间内

    for (int i = 0; i < vec_alignmentElements.size(); i++)
    {
        sum_dis_start += vec_alignmentElements[i].length;
        if (start < sum_dis_start)
        {
            flag_start = i;
            break;
        }
    }

    for (int i = 0; i < vec_alignmentElements.size(); i++)
    {
        sum_dis_end += vec_alignmentElements[i].length;
        if (end < sum_dis_end)
        {
            flag_end = i;
            break;
        }
    }

    /***************************************************起点段************************************************/
    vector<Vector3d> tedaqiaochaqi_points_start;
    if (vec_alignmentElements[flag_start].name == "line")
    {
        //首先确定起点点位
        double dis = start - (sum_dis_start - vec_alignmentElements[flag_start].length);
        Point1 line_direction;
        line_direction.x = (vec_alignmentElements[flag_start].endPt.x - vec_alignmentElements[flag_start].startPt.x) / vec_alignmentElements[flag_start].length;
        line_direction.y = (vec_alignmentElements[flag_start].endPt.y - vec_alignmentElements[flag_start].startPt.y) / vec_alignmentElements[flag_start].length;
        Point1 line_direction_chuizhi;
        line_direction_chuizhi.x = -line_direction.y;
        line_direction_chuizhi.y = line_direction.x;
        if ((line_direction.x * line_direction_chuizhi.y - line_direction.y * line_direction_chuizhi.x) > 0)//统一以线路左边为准
        {
            line_direction_chuizhi.x = -line_direction_chuizhi.x;
            line_direction_chuizhi.y = -line_direction_chuizhi.y;
        }
        Point1 startPt;
        startPt.x = vec_alignmentElements[flag_start].startPt.x + dis * line_direction.x;
        startPt.y = vec_alignmentElements[flag_start].startPt.y + dis * line_direction.y;
        if (sum_dis_start > end)
        {
            Point1 endPt;
            endPt.x = startPt.x + (end - start) * line_direction.x;
            endPt.y = startPt.y + (end - start) * line_direction.y;
            tedaqiaochaqi_points_start = tedaqiaochaqi_line(startPt, endPt);
        }
        else
        {
            tedaqiaochaqi_points_start = tedaqiaochaqi_line(startPt, vec_alignmentElements[flag_start].endPt);
        }
    }

    if (vec_alignmentElements[flag_start].name == "arc")
    {
        //首先确定起点点位
        double R = vec_alignmentElements[flag_start].R;
        double cx = vec_alignmentElements[flag_start].center.x;
        double cy = vec_alignmentElements[flag_start].center.y;
        double dis = start - (sum_dis_start - vec_alignmentElements[flag_start].length);
        double theta0 = atan2(vec_alignmentElements[flag_start].startPt.y - vec_alignmentElements[flag_start].center.y,
            vec_alignmentElements[flag_start].startPt.x - vec_alignmentElements[flag_start].center.x);
        double theta = theta0 + (vec_alignmentElements[flag_start].isCCW ? 1 : -1) * dis / vec_alignmentElements[flag_start].R;
        Point1 startPt;
        startPt.x = (cx + R * cos(theta));
        startPt.y = (cy + R * sin(theta));
        if (sum_dis_start > end)
        {
            theta = theta0 + (vec_alignmentElements[flag_start].isCCW ? 1 : -1) * (dis + end - start) / vec_alignmentElements[flag_start].R;
            Point1 endPt;
            endPt.x = (cx + R * cos(theta));
            endPt.y = (cy + R * sin(theta));
            tedaqiaochaqi_points_start = tedaqiaochaqi_arc(startPt, endPt, flag_start);
        }
        else
        {
            tedaqiaochaqi_points_start = tedaqiaochaqi_arc(startPt, vec_alignmentElements[flag_start].endPt, flag_start);
        }
    }

    if (vec_alignmentElements[flag_start].name == "spiral")
    {
        double A11 = vec_alignmentElements[flag_start].A;
        double dir_sign = vec_alignmentElements[flag_start].dir_sign;
        Point1 entryDir = vec_alignmentElements[flag_start].entryDir;

        if (vec_alignmentElements[flag_start - 1].name == "line")
        {
            //首先确定起点点位
            double dis = start - (sum_dis_start - vec_alignmentElements[flag_start].length);
            double l = dis;
            double x = l - pow(l, 5) / (40 * pow(A11, 4));
            double y = dir_sign * (pow(l, 3) / (6 * A11 * A11) - pow(l, 7) / (336 * pow(A11, 6)));

            // 坐标变换
            Point1 startPt;
            startPt.x = vec_alignmentElements[flag_start].startPt.x + x * entryDir.x - y * entryDir.y;
            startPt.y = vec_alignmentElements[flag_start].startPt.y + x * entryDir.y + y * entryDir.x;

            //std::cout << vec_alignmentElements[flag_start].startPt.x << " " << vec_alignmentElements[flag_start].startPt.y << endl;
            //std::cout << startPt.x << " " << startPt.y << endl;
            //std::cout << vec_alignmentElements[flag_start].length - dis << endl;

            if (sum_dis_start > end)
            {
                tedaqiaochaqi_points_start = tedaqiaochaqi_spiral_en(startPt, end-start, flag_start);
            }
            else
            {
                tedaqiaochaqi_points_start = tedaqiaochaqi_spiral_en(startPt, (vec_alignmentElements[flag_start].length-dis), flag_start);
            }
        }
        else
        {
            if (sum_dis_start > end)
            {
                //首先确定起点点位
                double dis = sum_dis_start - end;
                double l = dis;
                double x = l - pow(l, 5) / (40 * pow(A11, 4));
                double y = dir_sign * (pow(l, 3) / (6 * A11 * A11) - pow(l, 7) / (336 * pow(A11, 6)));
                // 坐标变换
                Point1 startPt;
                startPt.x = vec_alignmentElements[flag_start].endPt.x + x * entryDir.x - y * entryDir.y;
                startPt.y = vec_alignmentElements[flag_start].endPt.y + x * entryDir.y + y * entryDir.x;
                tedaqiaochaqi_points_start = tedaqiaochaqi_spiral_ex(startPt, end - start, flag_start);
            }
            else
            {
                tedaqiaochaqi_points_start = tedaqiaochaqi_spiral_ex(vec_alignmentElements[flag_start].endPt, sum_dis_start - start, flag_start);
            }
        }
    }
    tedaqiaochaqi_points.insert(tedaqiaochaqi_points.end(), tedaqiaochaqi_points_start.begin(), tedaqiaochaqi_points_start.end());
    /***********************************************************************************************************/

    /*****************************************************中间段************************************************/
    vector<Vector3d> tedaqiaochaqi_points_midlles;
    for (int i = flag_start + 1; i < flag_end; i++)
    {
        vector<Vector3d> tedaqiaochaqi_points_midlle;
        if (vec_alignmentElements[i].name == "line")
        {
            tedaqiaochaqi_points_midlle = tedaqiaochaqi_line(vec_alignmentElements[i].startPt, vec_alignmentElements[i].endPt);
        }
        if (vec_alignmentElements[i].name == "arc")
        {
            tedaqiaochaqi_points_midlle = tedaqiaochaqi_arc(vec_alignmentElements[i].startPt, vec_alignmentElements[i].endPt, i);
        }
        if (vec_alignmentElements[i].name == "spiral")
        {
            if (vec_alignmentElements[i - 1].name == "line")
                tedaqiaochaqi_points_midlle = tedaqiaochaqi_spiral_en(vec_alignmentElements[i].startPt, vec_alignmentElements[i].length, i);
            else
                tedaqiaochaqi_points_midlle = tedaqiaochaqi_spiral_ex(vec_alignmentElements[i].endPt, vec_alignmentElements[i].length, i);
        }

        tedaqiaochaqi_points_midlles.insert(tedaqiaochaqi_points_midlles.end(), tedaqiaochaqi_points_midlle.begin(), tedaqiaochaqi_points_midlle.end());
    }
    tedaqiaochaqi_points.insert(tedaqiaochaqi_points.end(), tedaqiaochaqi_points_midlles.begin(), tedaqiaochaqi_points_midlles.end());
    /***********************************************************************************************************/

    /*****************************************************末尾段************************************************/
    vector<Vector3d> tedaqiaochaqi_points_end;
    if (flag_start != flag_end)
    {
        if (vec_alignmentElements[flag_end].name == "line")
        {
            //首先确定终点点位
            double dis = end - (sum_dis_end - vec_alignmentElements[flag_end].length);
            Point1 line_direction;
            line_direction.x = (vec_alignmentElements[flag_end].endPt.x - vec_alignmentElements[flag_end].startPt.x) / vec_alignmentElements[flag_end].length;
            line_direction.y = (vec_alignmentElements[flag_end].endPt.y - vec_alignmentElements[flag_end].startPt.y) / vec_alignmentElements[flag_end].length;
            Point1 line_direction_chuizhi;
            line_direction_chuizhi.x = -line_direction.y;
            line_direction_chuizhi.y = line_direction.x;
            if ((line_direction.x * line_direction_chuizhi.y - line_direction.y * line_direction_chuizhi.x) > 0)//统一以线路左边为准
            {
                line_direction_chuizhi.x = -line_direction_chuizhi.x;
                line_direction_chuizhi.y = -line_direction_chuizhi.y;
            }
            Point1 startPt;
            startPt.x = vec_alignmentElements[flag_end].startPt.x;
            startPt.y = vec_alignmentElements[flag_end].startPt.y;

            Point1 endPt;
            endPt.x = startPt.x + dis * line_direction.x;
            endPt.y = startPt.y + dis * line_direction.y;
            tedaqiaochaqi_points_end = tedaqiaochaqi_line(startPt, endPt);
        }

        if (vec_alignmentElements[flag_end].name == "arc")
        {
            //首先确定终点点位
            double R = vec_alignmentElements[flag_end].R;
            double cx = vec_alignmentElements[flag_end].center.x;
            double cy = vec_alignmentElements[flag_end].center.y;
            double dis = end - (sum_dis_end - vec_alignmentElements[flag_end].length);
            double theta0 = atan2(vec_alignmentElements[flag_end].startPt.y - vec_alignmentElements[flag_end].center.y,
                vec_alignmentElements[flag_end].startPt.x - vec_alignmentElements[flag_end].center.x);
            double theta = theta0 + (vec_alignmentElements[flag_end].isCCW ? 1 : -1) * dis / vec_alignmentElements[flag_end].R;
            Point1 startPt;
            startPt.x = vec_alignmentElements[flag_end].startPt.x;
            startPt.y = vec_alignmentElements[flag_end].startPt.y;

            Point1 endPt;
            endPt.x = (cx + R * cos(theta));
            endPt.y = (cy + R * sin(theta));

            tedaqiaochaqi_points_end = tedaqiaochaqi_arc(startPt, endPt, flag_end);
        }

        if (vec_alignmentElements[flag_end].name == "spiral")
        {
            if (vec_alignmentElements[flag_end - 1].name == "line")
            {
                double dis = end - (sum_dis_end - vec_alignmentElements[flag_end].length);
                tedaqiaochaqi_points_end = tedaqiaochaqi_spiral_en(vec_alignmentElements[flag_end].startPt, dis, flag_end);
            }
            else
            {
                double A11 = vec_alignmentElements[flag_end].A;
                double dir_sign = vec_alignmentElements[flag_end].dir_sign;
                Point1 entryDir = vec_alignmentElements[flag_end].entryDir;

                //首先确定起点点位
                double dis = sum_dis_end - end;
                double l = dis;
                double x = l - pow(l, 5) / (40 * pow(A11, 4));
                double y = dir_sign * (pow(l, 3) / (6 * A11 * A11) - pow(l, 7) / (336 * pow(A11, 6)));
                // 坐标变换
                Point1 startPt;
                startPt.x = vec_alignmentElements[flag_end].endPt.x + x * entryDir.x - y * entryDir.y;
                startPt.y = vec_alignmentElements[flag_end].endPt.y + x * entryDir.y + y * entryDir.x;
                tedaqiaochaqi_points_end = tedaqiaochaqi_spiral_ex(startPt, vec_alignmentElements[flag_end].length-dis, flag_end);
            }
        }
    }
    tedaqiaochaqi_points.insert(tedaqiaochaqi_points.end(), tedaqiaochaqi_points_end.begin(), tedaqiaochaqi_points_end.end());
    /***********************************************************************************************************/
    return tedaqiaochaqi_points;
}

vector<Vector3d> AlignmentOutput::handongchaqi(double distance1)//涵洞插旗 给定里程 返回坐标点 切线(前进方向)及 切线垂直方向
{
    vector<Vector3d> handongchaqi;
    Vector3d handongchaqi_point;//涵洞插旗点位
    Vector3d handongchaqi_normal;//涵洞插旗法向量
    Vector3d handongchaqi_forward_direction;//涵洞插旗位置切线前进方向

    double sum_dis_start = 0;
    double sum_dis_end = 0;
    int flag_start = 0;//标记插旗起点在哪个线形区间内
    int flag_end = 0;//标记插旗终点在哪个线形区间内

    for (int i = 0; i < vec_alignmentElements.size(); i++)
    {
        sum_dis_start += vec_alignmentElements[i].length;
        if (distance1 < sum_dis_start)
        {
            flag_start = i;
            break;
        }
    }
    
    /***************************************************起点段************************************************/
    if (vec_alignmentElements[flag_start].name == "line")
    {
        //首先确定起点点位
        double dis = distance1 - (sum_dis_start - vec_alignmentElements[flag_start].length);
        Point1 line_direction;
        line_direction.x = (vec_alignmentElements[flag_start].endPt.x - vec_alignmentElements[flag_start].startPt.x) / vec_alignmentElements[flag_start].length;
        line_direction.y = (vec_alignmentElements[flag_start].endPt.y - vec_alignmentElements[flag_start].startPt.y) / vec_alignmentElements[flag_start].length;
        Point1 line_direction_chuizhi;
        line_direction_chuizhi.x = -line_direction.y;
        line_direction_chuizhi.y = line_direction.x;
        if ((line_direction.x * line_direction_chuizhi.y - line_direction.y * line_direction_chuizhi.x) > 0)//统一以线路左边为准
        {
            line_direction_chuizhi.x = -line_direction_chuizhi.x;
            line_direction_chuizhi.y = -line_direction_chuizhi.y;
        }
        Point1 startPt;
        startPt.x = vec_alignmentElements[flag_start].startPt.x + dis * line_direction.x;
        startPt.y = vec_alignmentElements[flag_start].startPt.y + dis * line_direction.y;

        handongchaqi_point[0] = startPt.x;
        handongchaqi_point[1] = startPt.y;
        handongchaqi_normal[0] = -line_direction.y;
        handongchaqi_normal[1] = line_direction.x;
        handongchaqi_forward_direction[0] = line_direction.x;
        handongchaqi_forward_direction[1] = line_direction.y;

        handongchaqi.push_back(handongchaqi_point);
        handongchaqi.push_back(handongchaqi_normal);
        handongchaqi.push_back(handongchaqi_forward_direction);
    }

    if (vec_alignmentElements[flag_start].name == "arc")
    {
        //首先确定起点点位
        double R = vec_alignmentElements[flag_start].R;
        double cx = vec_alignmentElements[flag_start].center.x;
        double cy = vec_alignmentElements[flag_start].center.y;
        double dis = distance1 - (sum_dis_start - vec_alignmentElements[flag_start].length);
        double theta0 = atan2(vec_alignmentElements[flag_start].startPt.y - vec_alignmentElements[flag_start].center.y,
            vec_alignmentElements[flag_start].startPt.x - vec_alignmentElements[flag_start].center.x);
        double theta = theta0 + (vec_alignmentElements[flag_start].isCCW ? 1 : -1) * dis / vec_alignmentElements[flag_start].R;
        double dis_delta = dis + 0.1;
        double theta_delta = theta0 + (vec_alignmentElements[flag_start].isCCW ? 1 : -1) * dis_delta / vec_alignmentElements[flag_start].R;

        Point1 startPt;
        startPt.x = (cx + R * cos(theta));
        startPt.y = (cy + R * sin(theta));

        Point1 startPt_delta;
        startPt_delta.x = (cx + R * cos(theta_delta));
        startPt_delta.y = (cy + R * sin(theta_delta));
        Vector3d qiexian;
        qiexian[0] = (startPt_delta.x - startPt.x) / distance(startPt, startPt_delta);
        qiexian[1] = (startPt_delta.y - startPt.y) / distance(startPt, startPt_delta);

        Vector3d qiexian_chuixian;
        qiexian_chuixian[0] = (cx - startPt.x) / sqrt((cx - startPt.x) * (cx - startPt.x) + (cy - startPt.y) * (cy - startPt.y));
        qiexian_chuixian[1] = (cy - startPt.y) / sqrt((cx - startPt.x) * (cx - startPt.x) + (cy - startPt.y) * (cy - startPt.y));
        qiexian_chuixian[2] = 0;
        if ((vec_alignmentElements[flag_start-1].entryDir.x * qiexian_chuixian[1] - qiexian_chuixian[0] * vec_alignmentElements[flag_start - 1].entryDir.y) > 0)//以左边为标准，与直线段部分采样保持一致
        {
            qiexian_chuixian[0] = -qiexian_chuixian[0];
            qiexian_chuixian[1] = -qiexian_chuixian[1];
        }

        handongchaqi_point[0] = startPt.x;
        handongchaqi_point[1] = startPt.y;
        handongchaqi_normal[0] = qiexian_chuixian[0];
        handongchaqi_normal[1] = qiexian_chuixian[1];
        handongchaqi_forward_direction[0] = qiexian[0];
        handongchaqi_forward_direction[1] = qiexian[1];

        handongchaqi.push_back(handongchaqi_point);
        handongchaqi.push_back(handongchaqi_normal);
        handongchaqi.push_back(handongchaqi_forward_direction);
    }

    if (vec_alignmentElements[flag_start].name == "spiral")
    {
        double A11 = vec_alignmentElements[flag_start].A;
        double dir_sign = vec_alignmentElements[flag_start].dir_sign;
        Point1 entryDir = vec_alignmentElements[flag_start].entryDir;

        if (vec_alignmentElements[flag_start - 1].name == "line")
        {
            //首先确定起点点位
            double dis = distance1 - (sum_dis_start - vec_alignmentElements[flag_start].length);
            double l = dis;
            double x = l - pow(l, 5) / (40 * pow(A11, 4));
            double y = dir_sign * (pow(l, 3) / (6 * A11 * A11) - pow(l, 7) / (336 * pow(A11, 6)));

            // 坐标变换
            Point1 startPt;
            startPt.x = vec_alignmentElements[flag_start].startPt.x + x * entryDir.x - y * entryDir.y;
            startPt.y = vec_alignmentElements[flag_start].startPt.y + x * entryDir.y + y * entryDir.x;

            double l_1 = dis + 0.1;
            double x_1 = l_1 - pow(l_1, 5) / (40 * pow(A11, 4));
            double y_1 = dir_sign * (pow(l_1, 3) / (6 * A11 * A11) - pow(l_1, 7) / (336 * pow(A11, 6)));
            /*}*/

            // 坐标变换
            Point1 p1;
            p1.x = vec_alignmentElements[flag_start].startPt.x + x_1 * entryDir.x - y_1 * entryDir.y;
            p1.y = vec_alignmentElements[flag_start].startPt.y + x_1 * entryDir.y + y_1 * entryDir.x;

            Vector3d qiexian;
            qiexian[0] = (p1.x - startPt.x) / distance(p1, startPt);
            qiexian[1] = (p1.y - startPt.y) / distance(p1, startPt);
            qiexian[2] = 0;

            Vector3d qiexian_chuixian;
            qiexian_chuixian[0] = -qiexian[1];
            qiexian_chuixian[1] = qiexian[0];

            if ((entryDir.x * qiexian_chuixian[1] - qiexian_chuixian[0] * entryDir.y) > 0)
            {
                qiexian_chuixian[0] = -qiexian_chuixian[0];
                qiexian_chuixian[1] = -qiexian_chuixian[1];
            }

            handongchaqi_point[0] = startPt.x;
            handongchaqi_point[1] = startPt.y;
            handongchaqi_normal[0] = qiexian_chuixian[0];
            handongchaqi_normal[1] = qiexian_chuixian[1];
            handongchaqi_forward_direction[0] = qiexian[0];
            handongchaqi_forward_direction[1] = qiexian[1];

            handongchaqi.push_back(handongchaqi_point);
            handongchaqi.push_back(handongchaqi_normal);
            handongchaqi.push_back(handongchaqi_forward_direction);
        }
        else
        {
                //首先确定起点点位
                double dis = sum_dis_start - distance1;
                double l = dis;
                double x = l - pow(l, 5) / (40 * pow(A11, 4));
                double y = dir_sign * (pow(l, 3) / (6 * A11 * A11) - pow(l, 7) / (336 * pow(A11, 6)));
                // 坐标变换
                Point1 startPt;
                startPt.x = vec_alignmentElements[flag_start].endPt.x + x * entryDir.x - y * entryDir.y;
                startPt.y = vec_alignmentElements[flag_start].endPt.y + x * entryDir.y + y * entryDir.x;

                double l_1 = dis + 0.1;
                double x_1 = l_1 - pow(l_1, 5) / (40 * pow(A11, 4));
                double y_1 = dir_sign * (pow(l_1, 3) / (6 * A11 * A11) - pow(l_1, 7) / (336 * pow(A11, 6)));
                /*}*/

                // 坐标变换
                Point1 p1;
                p1.x = vec_alignmentElements[flag_start].endPt.x + x_1 * entryDir.x - y_1 * entryDir.y;
                p1.y = vec_alignmentElements[flag_start].endPt.y + x_1 * entryDir.y + y_1 * entryDir.x;

                Vector3d qiexian;
                qiexian[0] = (p1.x - startPt.x) / distance(p1, startPt);
                qiexian[1] = (p1.y - startPt.y) / distance(p1, startPt);
                qiexian[2] = 0;

                Vector3d qiexian_chuixian;
                qiexian_chuixian[0] = -qiexian[1];
                qiexian_chuixian[1] = qiexian[0];

                if ((entryDir.x * qiexian_chuixian[1] - qiexian_chuixian[0] * entryDir.y) > 0)
                {
                    qiexian_chuixian[0] = -qiexian_chuixian[0];
                    qiexian_chuixian[1] = -qiexian_chuixian[1];
                }

                handongchaqi_point[0] = startPt.x;
                handongchaqi_point[1] = startPt.y;
                handongchaqi_normal[0] = qiexian_chuixian[0];
                handongchaqi_normal[1] = qiexian_chuixian[1];
                handongchaqi_forward_direction[0] = -qiexian[0];
                handongchaqi_forward_direction[1] = -qiexian[1];

                handongchaqi.push_back(handongchaqi_point);
                handongchaqi.push_back(handongchaqi_normal);
                handongchaqi.push_back(handongchaqi_forward_direction);
        }
    }
    /***************************************************起点段************************************************/

    return handongchaqi;
}

void AlignmentOutput::drawRawDataPoints()//绘制原始点位
{
    MyCloud mycloud_raw;
    for (int i = 0; i < dis_points.size(); i++)
    {
        pcl::PointXYZRGBA p1;
        p1.x = dis_points[i][1] - int(dis_points[0][1]);
        p1.y = dis_points[i][2] - int(dis_points[0][2]);
        p1.z = 0;
        mycloud_raw.cloud->points.push_back(p1);
    }
  
    MyCloudPtr cloud_raw = std::make_shared<MyCloud>();
    cloud_raw->fileBaseName = mycloud_raw.fileBaseName;
    cloud_raw->cloud = mycloud_raw.cloud;
    cloud_raw->offset.x() = double(int(dis_points[0][0]));
    cloud_raw->offset.y() = double(int(dis_points[0][1]));
    cloud_raw->toPointCloudGL();

    connect(renderWidget_->toolCamera.get(), &ToolCamera::posChanged, this, &AlignmentOutput::update_label_pos, Qt::UniqueConnection);
    QColor color_ = Qt::red;
    Eigen::Vector4i singleColor(0, 255, 0, 0);
    cloud_raw->setSingleColor(singleColor);
    cloud_raw->setPointSize(5);
    cloud_raw->setAttributeMode(RENDER_COLOR_MODE::COLOR_FROM_SINGLE);
    renderWidget_->addPointCloud(cloud_raw);

    for (int i = 0; i < pointsID_biaozhu.size(); i++)
    {
        pointsID_biaozhu[i].label->hide();
    }
    pointsID_biaozhu.clear();

    for (int i = 0; i < dis_points.size(); i++)
    {
        label_points la_po;
        la_po.point_3D.x() = dis_points[i][1] - int(dis_points[0][1]);
        la_po.point_3D.y() = dis_points[i][2] - int(dis_points[0][2]);
        la_po.point_3D.z() = 0;
        la_po.label_text = QString::number(int(dis_points[i][0]));
        Eigen::Vector2f label_Pos = renderWidget_->camera->convert_3dTo2d(la_po.point_3D);
        QLabel* label = new QLabel(this->renderWidget_);
        label->setAttribute(Qt::WA_TranslucentBackground, true);
        label->setText(la_po.label_text);
        label->setGeometry(label_Pos.x() - 1, label_Pos.y() + 1, 150, 30);
        QFont font("Arial", 10);
        label->setFont(font);
        la_po.label = label;
        pointsID_biaozhu.push_back(la_po);
    }

    /*for (int i = 0; i < pointsID_biaozhu.size(); i++)
    {
        pointsID_biaozhu[i].label->show();
    }*/
}