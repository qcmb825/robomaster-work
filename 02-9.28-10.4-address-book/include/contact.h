#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace address_book {

// 一条联系人记录。字段顺序与 contacts.txt 中每行的顺序一致：姓名|电话|QQ或邮箱
struct Contact {
    std::string name;
    std::string phone;
    std::string qqOrEmail;
};

// 文件读写 -------------------------------------------------------------
// 文件不存在不算错误：返回 true 且 out 为空，error 里给出提示文字供调用方打印。
bool loadFromFile(const std::string &path, std::vector<Contact> &out, std::string &error);
bool saveToFile(const std::string &path, const std::vector<Contact> &contacts,
                std::string &error);

// 单行 <-> 结构体。字段之间用 '|' 分隔，因为姓名里可能有空格。
std::string serialize(const Contact &c);
bool parse(const std::string &line, Contact &out);

// 校验：姓名和电话不能为空，字段中不允许出现分隔符 '|'。
bool isValid(const Contact &c, std::string &why);

// 查找：fuzzy=true 时按"包含"匹配，否则要求完全一致。返回匹配项在容器中的下标。
std::vector<std::size_t> findByName(const std::vector<Contact> &contacts,
                                    const std::string &name, bool fuzzy);

// 删除指定下标（调用方负责先把候选列出来让用户选）。
bool removeAt(std::vector<Contact> &contacts, std::size_t index, Contact &removed);

} // namespace address_book
