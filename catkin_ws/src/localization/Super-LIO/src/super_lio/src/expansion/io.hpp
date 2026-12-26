#pragma once
#include "common.hpp"
#include <filesystem>
#include <nlohmann/json.hpp>
namespace expansion {
namespace fs = std::filesystem;
using J = nlohmann::json;
using std::string;
string bytes(const fs::path&, size_t limit=8*1024*1024);
string sha(const string&);
string revision(const fs::path&);
void syncPath(const fs::path&);
void put(const fs::path&,const string&);
inline string canonical(const J& j) {return j.dump(-1,' ',true);}
inline string digest(const J& j) {return sha(canonical(j));}
Pose transform(const J&);
Pose validate(const J& frame,const J* previous,const string& segment);
J sealed(const fs::path&,const J& spec);
string storeScan(const fs::path&,int,const Scan&);
Scan scan(const fs::path&,int,const J&);
Cloud pcd(const fs::path&,const fs::path& dest={},const Scan& append={});
}  // namespace expansion
