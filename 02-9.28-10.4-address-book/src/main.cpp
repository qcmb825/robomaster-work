// 9.28–10.4 任务：简易通讯录管理系统
// 功能：添加 / 显示 / 按姓名查找 / 删除 / 保存并退出
// 数据文件：项目根目录的 contacts.txt
// 程序启动时读入，选择"保存并退出"时写回；文件不存在时从空通讯录开始

#include "contact.h"

#include <iostream>
#include <string>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#endif

using address_book::Contact;

namespace {

const char *kDataFile = "contacts.txt";

void printMenu() {
    std::cout << "\n========== 通讯录 ==========\n"
              << "  1. 添加联系人\n"
              << "  2. 显示所有联系人\n"
              << "  3. 按姓名查找\n"
              << "  4. 删除联系人\n"
              << "  5. 保存并退出\n"
              << "============================\n"
              << "请选择（1-5）：" << std::flush;
}

// 按"显示宽度"补空格：中文在 UTF-8 里 3 字节、终端占 2 列，
// 直接用 std::setw 会按字节补，中英混排就歪了。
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

void printHeader() {
    std::cout << padRight("序号", 5) << "| " << padRight("姓名", 12) << "| "
              << padRight("电话", 16) << "| QQ/邮箱" << std::endl;
    std::cout << std::string(56, '-') << std::endl;
}

void printOne(const std::vector<Contact> &list, std::size_t index) {
    const Contact &c = list[index];
    std::cout << padRight(std::to_string(index + 1), 5) << "| " << padRight(c.name, 12)
              << "| " << padRight(c.phone, 16) << "| " << c.qqOrEmail << std::endl;
}

std::string ask(const std::string &prompt) {
    std::cout << prompt << std::flush;
    std::string s;
    std::getline(std::cin, s);
    // 去掉首尾空白
    const auto b = s.find_first_not_of(" \t\r\n");
    if (b == std::string::npos) {
        return "";
    }
    const auto e = s.find_last_not_of(" \t\r\n");
    return s.substr(b, e - b + 1);
}

// 1. 添加（任务约定：姓名唯一，同名时提示并拒绝添加）
void doAdd(std::vector<Contact> &list) {
    Contact c;
    c.name = ask("姓名（回车取消）：");
    if (c.name.empty()) {
        std::cout << "已取消。" << std::endl;
        return;
    }

    // 先按姓名检查是否已存在：任务书约定"建议姓名唯一，添加同名联系人时提示并拒绝添加"
    const auto sameName = address_book::findByName(list, c.name, /*fuzzy=*/false);
    if (!sameName.empty()) {
        std::cout << "已存在姓名为 \"" << c.name << "\" 的联系人（电话 "
                  << list[sameName.front()].phone << "），拒绝添加同名联系人。" << std::endl
                  << "如需修改，请先删除原有记录。" << std::endl;
        return;
    }

    c.phone = ask("电话：");
    c.qqOrEmail = ask("QQ 或邮箱（可留空）：");

    std::string why;
    if (!address_book::isValid(c, why)) {
        std::cout << "添加失败：" << why << std::endl;
        return;
    }
    list.push_back(c);
    std::cout << "已添加：" << c.name << "（当前共 " << list.size() << " 条）" << std::endl;
    std::cout << "提示：选择 5 才会写回文件。" << std::endl;
}

// 2. 显示
void doShow(const std::vector<Contact> &list) {
    if (list.empty()) {
        std::cout << "通讯录为空。" << std::endl;
        return;
    }
    std::cout << "\n共 " << list.size() << " 条联系人：" << std::endl;
    printHeader();
    for (std::size_t i = 0; i < list.size(); ++i) {
        printOne(list, i);
    }
}

// 3. 查找
void doFind(const std::vector<Contact> &list) {
    const std::string key = ask("要查找的姓名（支持部分匹配，回车取消）：");
    if (key.empty()) {
        std::cout << "已取消。" << std::endl;
        return;
    }
    const auto hits = address_book::findByName(list, key, /*fuzzy=*/true);
    if (hits.empty()) {
        std::cout << "未找到姓名包含 \"" << key << "\" 的联系人。" << std::endl;
        return;
    }
    std::cout << "\n找到 " << hits.size() << " 条：" << std::endl;
    printHeader();
    for (auto idx : hits) {
        printOne(list, idx);
    }
}

// 4. 删除（重名时让用户选具体一条）
void doRemove(std::vector<Contact> &list) {
    const std::string key = ask("要删除的姓名（回车取消）：");
    if (key.empty()) {
        std::cout << "已取消。" << std::endl;
        return;
    }
    const auto hits = address_book::findByName(list, key, /*fuzzy=*/false);
    if (hits.empty()) {
        std::cout << "没有姓名为 \"" << key << "\" 的联系人。" << std::endl;
        return;
    }

    std::size_t target = hits.front();
    if (hits.size() > 1) {
        std::cout << "\n存在 " << hits.size() << " 个同名联系人，请选择要删除的序号："
                  << std::endl;
        printHeader();
        for (auto idx : hits) {
            printOne(list, idx);
        }
        const std::string sel = ask("输入上面表格中的序号（回车取消）：");
        if (sel.empty()) {
            std::cout << "已取消。" << std::endl;
            return;
        }
        try {
            const long n = std::stol(sel);
            bool valid = false;
            for (auto idx : hits) {
                if (static_cast<long>(idx + 1) == n) {
                    target = idx;
                    valid = true;
                    break;
                }
            }
            if (!valid) {
                std::cout << "序号不在候选范围内，已取消。" << std::endl;
                return;
            }
        } catch (const std::exception &) {
            std::cout << "输入不是数字，已取消。" << std::endl;
            return;
        }
    }

    Contact removed;
    if (!address_book::removeAt(list, target, removed)) {
        std::cout << "删除失败。" << std::endl;
        return;
    }
    std::cout << "已删除：" << removed.name << " " << removed.phone << "（剩余 "
              << list.size() << " 条）" << std::endl;
    std::cout << "提示：选择 5 才会写回文件。" << std::endl;
}

} // namespace

int main() {
#ifdef _WIN32
    SetConsoleOutputCP(CP_UTF8);
#endif

    std::vector<Contact> contacts;
    std::string msg;
    if (!address_book::loadFromFile(kDataFile, contacts, msg)) {
        std::cout << "读取失败：" << msg << std::endl;
        return 1;
    }
    if (!msg.empty()) {
        std::cout << "提示：" << msg << std::endl;
    }
    std::cout << "启动完成，从 " << kDataFile << " 读入 " << contacts.size()
              << " 条联系人。" << std::endl;

    bool running = true;
    while (running) {
        printMenu();
        std::string choice;
        if (!std::getline(std::cin, choice)) {
            // EOF：当作退出处理，并保存
            break;
        }
        if (choice.empty()) {
            continue;
        }
        switch (choice[0]) {
        case '1':
            doAdd(contacts);
            break;
        case '2':
            doShow(contacts);
            break;
        case '3':
            doFind(contacts);
            break;
        case '4':
            doRemove(contacts);
            break;
        case '5':
            running = false;
            break;
        default:
            std::cout << "无效选择，请输入 1-5。" << std::endl;
            break;
        }
    }

    // 退出前保存
    if (!address_book::saveToFile(kDataFile, contacts, msg)) {
        std::cout << "保存失败：" << msg << std::endl;
        return 1;
    }
    std::cout << "已保存 " << contacts.size() << " 条联系人到 " << kDataFile << "，退出。"
              << std::endl;
    return 0;
}
