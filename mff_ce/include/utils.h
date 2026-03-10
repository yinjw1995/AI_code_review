#pragma once
#include <vector>
#include <fstream>
#include <sstream>
#include <memory>
#include <cstring>
#include <string>
#include <sys/stat.h>
#include <unistd.h>
#include <iomanip>

inline std::string readFile(const char* path) {
  std::shared_ptr<FILE> fp(fopen(path, "r"), [](FILE* file) { fclose(file); });
  if (fp == nullptr) return "";
  fseek(fp.get(), 0, SEEK_END);
  std::vector<char> content(ftell(fp.get()));
  fseek(fp.get(), 0, SEEK_SET);
  auto rst
    = (fread(content.data(), 1, content.size(), fp.get()) == content.size());
  if (!rst) { return ""; }
  return std::string(content.begin(), content.end());
}

inline int createDir(const char* sPathName) {
  char DirName[256];
  strcpy(DirName, sPathName);
  int i, len = strlen(DirName);
  if (DirName[len - 1] != '/') strcat(DirName, "/");

  len = strlen(DirName);
  std::string DirName_str = DirName;

  for (i = 1; i < len; i++) {
    if (DirName[i] == '/') {
      DirName[i] = 0;
      if (access(DirName, 0) != 0) {
        if (mkdir(DirName, 0777) == -1) { return -1; }
      }
      DirName[i] = '/';
    }
  }
  return 0;
}