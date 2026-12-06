#include "contact.h"

#include <fstream>
#include <sstream>

namespace address_book {

namespace {
constexpr char kSep = '|';

std::string trim(const std::string &s) {
    const auto begin = s.find_first_not_of(" \t\r\n");
    if (begin == std::string::npos) {
        return "";
    }
    const auto end = s.find_last_not_of(" \t\r\n");
    return s.substr(begin, end - begin + 1);
}
} // namespace

bool isValid(const Contact &c, std::string &why) {
    if (trim(c.name).empty()) {
        why = "姓名不能为空";
        return false;
    }
    if (trim(c.phone).empty()) {
        why = "电话不能为空";
        return false;
    }
    // 分隔符不能出现在字段里，否则保存后再读会串列
    for (const auto *field : {&c.name, &c.phone, &c.qqOrEmail}) {
        if (field->find(kSep) != std::string::npos) {
            why = "字段中不能包含分隔符 '|'";
            return false;
        }
    }
    // 电话只允许数字、加号、减号、空格，避免把姓名误填进电话
    for (char ch : c.phone) {
        const bool ok = (ch >= '0' && ch <= '9') || ch == '+' || ch == '-' || ch == ' ';
        if (!ok) {
            why = "电话只能包含数字、'+'、'-' 和空格";
            return false;
        }
    }
    return true;
}

std::string serialize(const Contact &c) {
    std::ostringstream oss;
    oss << c.name << kSep << c.phone << kSep << c.qqOrEmail;
    return oss.str();
}

bool parse(const std::string &line, Contact &out) {
    std::istringstream iss(line);
    std::string field;
    std::vector<std::string> fields;
    while (std::getline(iss, field, kSep)) {
        fields.push_back(trim(field));
    }
    // 允许只有两列（没有填 QQ/邮箱）
    if (fields.size() < 2) {
        return false;
    }
    out.name = fields[0];
    out.phone = fields[1];
    out.qqOrEmail = fields.size() >= 3 ? fields[2] : "";
    return !out.name.empty();
}

bool loadFromFile(const std::string &path, std::vector<Contact> &out, std::string &error) {
    out.clear();
    std::ifstream fin(path);
    if (!fin.is_open()) {
        // 第一次运行时文件还不存在，这是正常情况
        error = "通讯录文件 " + path + " 不存在，按空通讯录启动（退出时会自动创建）";
        return true;
    }

    std::string line;
    int lineNo = 0;
    int badLines = 0;
    while (std::getline(fin, line)) {
        ++lineNo;
        const std::string t = trim(line);
        if (t.empty() || t[0] == '#') {
            continue;
        }
        Contact c;
        if (!parse(t, c)) {
            ++badLines;
            continue;
        }
        out.push_back(c);
    }

    error.clear();
    if (badLines > 0) {
        error = "有 " + std::to_string(badLines) + " 行格式不正确，已跳过";
    }
    return true;
}

bool saveToFile(const std::string &path, const std::vector<Contact> &contacts,
                std::string &error) {
    std::ofstream fout(path, std::ios::trunc);
    if (!fout.is_open()) {
        error = "无法写入文件 " + path + "（路径或权限问题）";
        return false;
    }
    // 第一行写注释，方便人直接打开看格式
    fout << "# 通讯录数据文件，格式：姓名|电话|QQ或邮箱\n";
    for (const auto &c : contacts) {
        fout << serialize(c) << '\n';
    }
    if (!fout.good()) {
        error = "写入过程中出错，文件可能不完整";
        return false;
    }
    error.clear();
    return true;
}

std::vector<std::size_t> findByName(const std::vector<Contact> &contacts,
                                    const std::string &name, bool fuzzy) {
    std::vector<std::size_t> hits;
    const std::string key = trim(name);
    if (key.empty()) {
        return hits;
    }
    for (std::size_t i = 0; i < contacts.size(); ++i) {
        const bool matched = fuzzy ? (contacts[i].name.find(key) != std::string::npos)
                                   : (contacts[i].name == key);
        if (matched) {
            hits.push_back(i);
        }
    }
    return hits;
}

bool removeAt(std::vector<Contact> &contacts, std::size_t index, Contact &removed) {
    if (index >= contacts.size()) {
        return false;
    }
    removed = contacts[index];
    contacts.erase(contacts.begin() + static_cast<std::ptrdiff_t>(index));
    return true;
}

} // namespace address_book
