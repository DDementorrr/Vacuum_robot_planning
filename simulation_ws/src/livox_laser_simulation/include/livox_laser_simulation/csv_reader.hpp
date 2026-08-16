//
// Created by lfc on 2021/3/1.
//

#ifndef SRC_GAZEBO_CSV_READER_HPP
#define SRC_GAZEBO_CSV_READER_HPP

#include <fstream>
#include <sstream>
#include <string>
#include <vector>

class CsvReader {
 public:
    static bool ReadCsvFile(std::string file_name, std::vector<std::vector<double>>& datas) {
        std::fstream file_stream;
        file_stream.open(file_name, std::ios::in);
        if (file_stream.is_open()) {
            std::string header;
            std::getline(file_stream, header, '\n');
            while (file_stream.good()) {
                std::string line_str;
                if (!std::getline(file_stream, line_str) || line_str.empty()) {
                    continue;
                }
                std::stringstream line_stream;
                line_stream << line_str;
                std::vector<double> data;
                try {
                    std::string value;
                    while (std::getline(line_stream, value, ',')) {
                        data.push_back(std::stod(value));
                    }
                } catch (...) {
                    std::cerr << "cannot convert str:" << line_str << "\n";
                    continue;
                }
                if (data.size() == 3) {
                    datas.push_back(data);
                }
            }
            std::cerr << "data size:" << datas.size() << "\n";
            return true;
        } else {
            std::cerr << "cannot read csv file!" << file_name << "\n";
        }
        return false;
    }
};

#endif  // SRC_GAZEBO_CSV_READER_HPP
