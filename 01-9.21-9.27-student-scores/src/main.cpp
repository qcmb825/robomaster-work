// 9.21–9.27 任务：学生成绩统计器
//
// 任务书的输入约定：第一行输入学生人数 n，接下来 n 行每行 `姓名 学号 成绩`
// 输出：平均分（两位小数）、最高分、最低分、及格/不及格人数、按成绩降序的学生列表
//
// 用法：
//   student_scores                      键盘输入：先输人数，再输 n 行
//   student_scores data/students.txt    从文件读（附加功能，方便演示与自测）
//
// 编译：cmake -S . -B build -G Ninja && cmake --build build

#include <algorithm>
#include <cstddef>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#endif

// ---------- 数据结构 ----------

struct Student {
    std::string name; // 姓名（本任务约定不含空格）
    std::string id;   // 学号：本质是标识符，不参与运算，所以用 string
    int score = 0;    // 成绩：0~100 的整数
};

struct Stats {
    std::size_t count = 0;
    double sum = 0.0;   // 用 double 累加，避免整数除法把平均分算成整数
    double average = 0.0;
    int maxScore = 0;
    int minScore = 0;
    std::string maxName;
    std::string minName;
    int passCount = 0; // >= 60
    int failCount = 0; // < 60
};

// 及格线集中一处，保证"及格人数"和"不及格名单"用同一标准
constexpr int kPassLine = 60;
constexpr int kMinScore = 0;
constexpr int kMaxScore = 100;

// ---------- 函数声明（任务要求至少 3 个，这里拆了 6 个） ----------

std::vector<Student> readFromStdin();
std::vector<Student> readFromFile(const std::string &path);
Stats computeStats(const std::vector<Student> &students);
void sortByScoreDesc(std::vector<Student> &students);
void printStudents(const std::vector<Student> &students);
void findByName(const std::vector<Student> &students, const std::string &name);
void printFailed(const std::vector<Student> &students);

std::string trim(const std::string &s);
std::size_t displayWidth(const std::string &text);
std::string padRight(const std::string &text, std::size_t target);
void printTableHeader();
void printOne(const Student &s, std::size_t index);

// ---------- main ----------

int main(int argc, char **argv) {
#ifdef _WIN32
    SetConsoleOutputCP(CP_UTF8); // 防止中文输出乱码
#endif

    std::vector<Student> students;
    if (argc > 1) {
        // 附加功能：从文件读，便于重复演示（任务书没要求，但调试时省事）
        students = readFromFile(argv[1]);
        if (students.empty()) {
            std::cout << "提示：文件 " << argv[1] << " 中没有读到有效学生记录。" << std::endl;
        }
    } else {
        students = readFromStdin();
    }

    // 人数为 0：正常结束，不做除法、不访问空数组
    if (students.empty()) {
        std::cout << "当前没有学生数据。" << std::endl;
        return 0;
    }

    // ---- 录入结果输出 ----
    // 任务书要求运行截图至少包含"学生信息输入结果"，所以读入后先把原始录入顺序打一遍，
    // 让截图能同时看到：录入结果 -> 统计结果 -> 排序后列表。
    std::cout << "\n===== 学生信息输入结果（共 " << students.size() << " 人）=====" << std::endl;
    printStudents(students);

    const Stats stats = computeStats(students);

    // ---- 统计输出（平均分保留两位小数）----
    std::cout << "\n===== 成绩统计 =====" << std::endl;
    std::cout << "平均分：" << std::fixed << std::setprecision(2) << stats.average << std::endl;
    std::cout << "最高分：" << stats.maxScore;
    if (!stats.maxName.empty()) {
        std::cout << "（" << stats.maxName << "）";
    }
    std::cout << std::endl;
    std::cout << "最低分：" << stats.minScore;
    if (!stats.minName.empty()) {
        std::cout << "（" << stats.minName << "）";
    }
    std::cout << std::endl;
    std::cout << "及格人数：" << stats.passCount << std::endl;
    std::cout << "不及格人数：" << stats.failCount << std::endl;

    // ---- 排序输出 ----
    sortByScoreDesc(students);
    std::cout << "\n===== 排序后的学生信息 =====" << std::endl;
    printStudents(students);

    // ---- 附加功能：按姓名查找 ----
    std::cout << "\n请输入要查找的姓名（直接回车跳过）：" << std::flush;
    std::string keyword;
    if (std::getline(std::cin, keyword)) {
        keyword = trim(keyword);
        if (!keyword.empty()) {
            findByName(students, keyword);
        }
    }

    // ---- 附加功能：不及格名单 ----
    std::cout << std::endl;
    printFailed(students);
    return 0;
}

// ---------- 工具函数 ----------

std::string trim(const std::string &s) {
    const auto begin = s.find_first_not_of(" \t\r\n");
    if (begin == std::string::npos) {
        return "";
    }
    const auto end = s.find_last_not_of(" \t\r\n");
    return s.substr(begin, end - begin + 1);
}

// UTF-8 显示宽度：include <iomanip> 的 setw 数的是字节，中文会歪，所以自己算列宽
std::size_t displayWidth(const std::string &text) {
    std::size_t width = 0;
    for (std::size_t i = 0; i < text.size();) {
        const unsigned char c = static_cast<unsigned char>(text[i]);
        if (c < 0x80) {
            width += 1;
            i += 1;
        } else if ((c >> 5) == 0x6) {
            width += 1;
            i += 2;
        } else if ((c >> 4) == 0xE) {
            width += 2;
            i += 3;
        } else if ((c >> 3) == 0x1E) {
            width += 2;
            i += 4;
        } else {
            width += 1;
            i += 1;
        }
    }
    return width;
}

std::string padRight(const std::string &text, std::size_t target) {
    const std::size_t w = displayWidth(text);
    return w >= target ? text : text + std::string(target - w, ' ');
}

// ---------- 函数 1：键盘输入（按任务书格式：先人数，再 n 行） ----------

std::vector<Student> readFromStdin() {
    std::vector<Student> students;

    std::cout << "请输入学生人数 n：" << std::flush;
    std::string line;
    if (!std::getline(std::cin, line)) {
        return students;
    }
    line = trim(line);
    if (line.empty()) {
        return students; // 没输人数，按 0 人处理
    }

    int n = 0;
    try {
        n = std::stoi(line);
    } catch (const std::exception &) {
        std::cout << "人数不是整数，按 0 人处理。" << std::endl;
        return students;
    }
    if (n <= 0) {
        std::cout << "人数为 " << n << "，没有学生数据。" << std::endl;
        return students;
    }

    std::cout << "请依次输入 " << n << " 行：姓名 学号 成绩（成绩 0~" << kMaxScore << "）"
              << std::endl;
    students.reserve(static_cast<std::size_t>(n));

    // 用 while 而不是 for：空行/格式错误时**不占用名额**，让用户重输这一行，
    // 否则按错一个回车就会少录一名学生。
    while (static_cast<int>(students.size()) < n) {
        const int idx = static_cast<int>(students.size()) + 1;
        std::cout << "  [" << idx << "/" << n << "] " << std::flush;

        if (!std::getline(std::cin, line)) {
            std::cout << "\n输入提前结束，已录入 " << students.size() << " 名学生。" << std::endl;
            break;
        }
        line = trim(line);
        if (line.empty()) {
            std::cout << "  空行不算一名学生，请重新输入第 " << idx << " 名。" << std::endl;
            continue;
        }

        std::istringstream iss(line);
        Student s;
        if (!(iss >> s.name >> s.id >> s.score)) {
            std::cout << "  格式不对，请重新输入第 " << idx
                      << " 名（正确格式：姓名 学号 成绩）" << std::endl;
            continue;
        }
        if (s.score < kMinScore || s.score > kMaxScore) {
            std::cout << "  成绩 " << s.score << " 不在 " << kMinScore << "~" << kMaxScore
                      << " 范围，请重新输入第 " << idx << " 名。" << std::endl;
            continue;
        }
        students.push_back(s);
    }
    return students;
}

// ---------- 函数 1b：从文件读（附加功能） ----------

std::vector<Student> readFromFile(const std::string &path) {
    std::vector<Student> students;
    std::ifstream fin(path);
    if (!fin.is_open()) {
        std::cout << "错误：打不开文件 " << path << std::endl;
        return students;
    }

    std::string name, id, line;
    int score = 0;
    while (std::getline(fin, line)) {
        line = trim(line);
        if (line.empty() || line[0] == '#') {
            continue;
        }
        std::istringstream iss(line);
        if (!(iss >> name >> id >> score)) {
            std::cout << "  跳过无法解析的行：" << line << std::endl;
            continue;
        }
        if (score < kMinScore || score > kMaxScore) {
            std::cout << "  跳过成绩越界的行：" << line << std::endl;
            continue;
        }
        Student s;
        s.name = name;
        s.id = id;
        s.score = score;
        students.push_back(s);
    }
    return students;
}

// ---------- 函数 2：统计 ----------

Stats computeStats(const std::vector<Student> &students) {
    Stats st;
    if (students.empty()) {
        return st; // 空数据直接返回，调用方不会再做除法
    }

    st.count = students.size();
    st.maxScore = students.front().score;
    st.minScore = students.front().score;
    st.maxName = students.front().name;
    st.minName = students.front().name;

    for (const auto &s : students) {
        st.sum += s.score; // sum 是 double：这里就是任务书提醒的"整数除法"陷阱的规避点
        if (s.score > st.maxScore) {
            st.maxScore = s.score;
            st.maxName = s.name;
        }
        if (s.score < st.minScore) {
            st.minScore = s.score;
            st.minName = s.name;
        }
        if (s.score >= kPassLine) {
            ++st.passCount;
        } else {
            ++st.failCount;
        }
    }
    st.average = st.sum / static_cast<double>(st.count);
    return st;
}

// ---------- 函数 3：排序 ----------

void sortByScoreDesc(std::vector<Student> &students) {
    // stable_sort：成绩相同时保持输入顺序（任务书允许"保持原来的顺序"）
    std::stable_sort(students.begin(), students.end(),
                     [](const Student &a, const Student &b) { return a.score > b.score; });
}

// ---------- 函数 4：输出 ----------

void printTableHeader() {
    std::cout << padRight("序号", 6) << padRight("姓名", 12) << padRight("学号", 14)
              << "成绩" << std::endl;
    std::cout << std::string(38, '-') << std::endl;
}

void printOne(const Student &s, std::size_t index) {
    std::cout << padRight(std::to_string(index + 1), 6) << padRight(s.name, 12)
              << padRight(s.id, 14) << s.score << std::endl;
}

void printStudents(const std::vector<Student> &students) {
    printTableHeader();
    for (std::size_t i = 0; i < students.size(); ++i) {
        printOne(students[i], i);
    }
}

// ---------- 函数 5：按姓名查找（附加） ----------

void findByName(const std::vector<Student> &students, const std::string &name) {
    std::cout << "\n===== 查找 \"" << name << "\" =====" << std::endl;
    int found = 0;
    printTableHeader();
    for (std::size_t i = 0; i < students.size(); ++i) {
        if (students[i].name.find(name) != std::string::npos) {
            printOne(students[i], i);
            ++found;
        }
    }
    if (found == 0) {
        std::cout << "未找到姓名包含 \"" << name << "\" 的学生。" << std::endl;
    } else {
        std::cout << "共找到 " << found << " 条。" << std::endl;
    }
}

// ---------- 函数 6：不及格名单（附加） ----------

void printFailed(const std::vector<Student> &students) {
    std::vector<Student> failed;
    for (const auto &s : students) {
        if (s.score < kPassLine) {
            failed.push_back(s);
        }
    }
    std::cout << "===== 不及格名单（成绩 < " << kPassLine << "）=====" << std::endl;
    if (failed.empty()) {
        std::cout << "没有不及格学生。" << std::endl;
        return;
    }
    printTableHeader();
    for (std::size_t i = 0; i < failed.size(); ++i) {
        printOne(failed[i], i);
    }
    std::cout << "不及格人数：" << failed.size() << std::endl;
}
