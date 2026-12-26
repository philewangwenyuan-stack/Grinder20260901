#include "io.hpp"
#include <openssl/evp.h>
#include <fcntl.h>
#include <unistd.h>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <cstring>
#include <regex>
#include <map>

namespace expansion {
namespace {
struct Hash {
    std::unique_ptr<EVP_MD_CTX,decltype(&EVP_MD_CTX_free)> ctx{EVP_MD_CTX_new(), EVP_MD_CTX_free};
    Hash(){require(ctx && EVP_DigestInit_ex(ctx.get(),EVP_sha256(),nullptr)==1,"hash_init");}
    void add(const void* p,size_t n){require(EVP_DigestUpdate(ctx.get(),p,n)==1,"hash_update");}
    string finish(){
        unsigned char out[EVP_MAX_MD_SIZE];
        unsigned n=0;
        require(EVP_DigestFinal_ex(ctx.get(),out,&n)==1,"hash_finish");
        std::ostringstream ss;
        for(unsigned i=0;i<n;++i) ss<<std::hex<<std::setw(2)<<std::setfill('0')<<int(out[i]);
        return ss.str();
    }
};
string filename(int i){
    std::ostringstream ss;
    ss<<std::setfill('0')<<std::setw(6)<<i<<".npy";
    return ss.str();
}
double number(const J& j){
    string text=j.get<string>();
    size_t n;
    double value=std::stod(text,&n);
    require(n==text.size() && std::isfinite(value),"invalid_number");
    return value;
}
}
string bytes(const fs::path& p,size_t limit){
    auto n=fs::file_size(p);
    require(n<=limit,"input_too_large");
    string data(n,0);
    std::ifstream stream(p,std::ios::binary);
    require(bool(stream.read(data.data(),n)) && stream.peek()==EOF,"input_changed");
    return data;
}
string sha(const string& data){
    Hash h;
    h.add(data.data(),data.size());
    return h.finish();
}
string revision(const fs::path& root){
    Hash h;
    std::vector<char> buf(1024*1024);
    for(const char* file:{"loc_map.pcd","plan_map.pcd","map.yaml","map.pgm"}){
        h.add(file,std::strlen(file)+1);
        std::ifstream stream(root/file,std::ios::binary);
        require(stream.good(),"missing_asset");
        while(stream.read(buf.data(),buf.size()) || stream.gcount()) h.add(buf.data(),stream.gcount());
        require(stream.eof() && !stream.bad(),"asset_read");
    }
    return h.finish();
}
void syncPath(const fs::path& path){
    int fd=::open(path.c_str(),O_RDONLY|O_CLOEXEC);
    require(fd>=0,"sync_open");
    int result=::fsync(fd);
    require(::close(fd)==0 && result==0,"sync_failed");
}
void put(const fs::path& path,const string& data){
    auto temp=path.string()+".tmp."+std::to_string(::getpid());
    std::ofstream out(temp,std::ios::binary);
    out.write(data.data(),data.size());
    out.close();
    require(out.good(),"write_failed");
    syncPath(temp);
    fs::rename(temp,path);
    syncPath(path.parent_path());
}
Pose transform(const J& item){
    std::istringstream in(item.get<string>());
    Pose pose;
    for(int i=0;i<12;++i) require(bool(in>>pose.data()[i]),"invalid_transform");
    string trailing;
    auto r=pose.leftCols<3>();
    require(!(in>>trailing) && pose.allFinite() && r.determinant()>0 &&
        (r.transpose()*r-Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff()<1e-4,"invalid_transform");
    return pose;
}
Pose validate(const J& frame,const J* previous,const string& segment){
    const auto& meta=frame.at("meta");
    auto stamp=frame.at("stamp_ns").get<int64_t>();
    auto seq=number(meta.at("sample_sequence"));
    auto ratio=number(meta.at("inlier_ratio"));
    require(stamp>0 && seq>=1 && std::floor(seq)==seq &&
        (meta.at("base_only")=="true" || (!segment.empty() && meta.at("base_only")=="false" &&
        meta.at("tracking_segment")==segment)) && meta.at("kf_updates_finite")=="true" &&
        meta.at("converged")=="true" && number(meta.at("valid_correspondences"))>=30 &&
        ratio>0 && ratio<=1 && number(meta.at("fitness_m2"))>=0,"base_quality");
    Pose pose=transform(meta.at("map_from_imu"));
    for(auto key:{"imu_from_lidar","imu_from_base"}){
        transform(meta.at(key));
        require(!previous || previous->at("meta").at(key)==meta.at(key),"calibration_changed");
    }
    if(previous){
        auto& old=previous->at("meta");
        require(seq==number(old.at("sample_sequence"))+1,"sample_gap");
        double dt=(stamp-previous->at("stamp_ns").get<int64_t>())*1e-9;
        require(dt>0 && dt<=.8,"time_gap");
        Pose prev=transform(old.at("map_from_imu"));
        require((pose.col(3)-prev.col(3)).norm()<=.08+dt*1.2 &&
            (pose.leftCols<3>().transpose()*prev.leftCols<3>()).trace()>=1+2*std::cos(.1+dt*1.6),"pose_jump");
    }
    return pose;
}
J sealed(const fs::path& root,const J& spec){
    // Legacy seals contain floating-point timestamps. Hash the original sorted JSON
    // without the checksum field to preserve the original decimal representation.
    string raw=bytes(root/"session.json");
    J session=J::parse(raw);
    string key="\"checksum\":"+canonical(session.at("checksum"))+",";
    auto pos=raw.find(key);
    require(pos!=string::npos && sha(raw.erase(pos,key.size()))==session.at("checksum") &&
        session.at("schema")==1 && session.at("state")=="sealed" && session.at("reason")=="","unsealed");
    require(session.at("map_id")==spec.at("map") && session.at("publication")==spec.at("parent") &&
        session.at("map_revision")==spec.at("revision"),"stale_segment");
    const auto& frames=session.at("frames");
    require(frames.is_array() && frames.size()>=7 && frames.size()<=600,"invalid_length");
    string segment=session.value("segment","");
    require(segment.empty() || segment==root.filename().string(),"invalid_segment");
    for(size_t i=0;i<frames.size();++i){
        validate(frames.at(i),i?&frames.at(i-1):nullptr,segment);
        if(i<3 || i+3>=frames.size()) require(frames.at(i).at("meta").at("base_only")=="true","missing_anchor");
    }
    return session;
}
string storeScan(const fs::path& root,int i,const Scan& cloud){
    require(fs::space(root).available>(512ULL<<20),"insufficient_storage");
    require(cloud.rows()>=30 && cloud.rows()<=8192 && cloud.allFinite(),"invalid_cloud");
    string hdr="{'descr': '<f4', 'fortran_order': False, 'shape': ("+std::to_string(cloud.rows())+", 3), }";
    hdr+=string(63-(10+hdr.size())%64,' ')+"\n";
    string data="\x93NUMPY\x01";
    data+=char(0);
    data+=char(hdr.size());
    data+=char(0);
    data+=hdr;
    data.append(reinterpret_cast<const char*>(cloud.data()),cloud.rows()*12);
    put(root/filename(i),data);
    return sha(data);
}
Scan scan(const fs::path& root,int i,const J& frame){
    auto data=bytes(root/filename(i),200000);
    require(sha(data)==frame.at("sha256") && data.size()>=10 && !std::memcmp(data.data(),"\x93NUMPY\x01\x00",8),"frame_changed");
    int n=uint8_t(data[8])+256*uint8_t(data[9]);
    static const std::regex format(R"(\{'descr': '<f4', 'fortran_order': False, 'shape': \(([0-9]+), 3\), \} *\n)");
    string header=data.substr(10,n);
    std::smatch match;
    require(std::regex_match(header,match,format),"invalid_npy");
    int rows=std::stoi(match[1].str());
    require(rows>=30 && rows<=8192 && data.size()==size_t(10+n+rows*12),"invalid_cloud");
    Scan cloud(rows,3);
    std::memcpy(cloud.data(),data.data()+10+n,rows*12);
    require(cloud.allFinite(),"invalid_cloud");
    return cloud;
}

Cloud pcd(const fs::path& path,const fs::path& dest,const Scan& extra){
    // Preserve all original fields (including intensity and padding) byte-for-byte.
    std::ifstream in(path,std::ios::binary);
    std::map<string,std::vector<string>> fields;
    std::vector<std::pair<string,string>> header;
    string line;
    while(std::getline(in,line)){
        require(in.tellg()>=0 && in.tellg()<65536,"pcd_header");
        std::istringstream row(line);
        string key,token;
        row>>key;
        header.emplace_back(key,line);
        if(key.empty() || key[0]=='#') continue;
        require(!fields.count(key),"pcd_header");
        while(row>>token) fields[key].push_back(token);
        if(key=="DATA") break;
    }
    auto& names=fields["FIELDS"];
    int count=std::stoi(fields["POINTS"].at(0));
    require(count>=30 && count+extra.rows()<=5000000 && fields["DATA"].at(0)=="binary" &&
        fields["HEIGHT"].at(0)=="1" && std::stoi(fields["WIDTH"].at(0))==count,"pcd_format");
    int stride=0;
    std::array<int,3> xyz{-1,-1,-1};
    for(size_t i=0;i<names.size();++i){
        int size=std::stoi(fields["SIZE"].at(i));
        int reps=fields["COUNT"].empty()?1:std::stoi(fields["COUNT"].at(i));
        require(size>0 && size<=8 && reps>0 && reps<=256,"pcd_field");
        for(int d=0;d<3;++d) if(names[i]==string(1,"xyz"[d])){
            require(size==4 && reps==1 && fields["TYPE"].at(i)=="F" && xyz[d]<0,"pcd_xyz");
            xyz[d]=stride;
        }
        stride+=size*reps;
        require(stride<=256,"pcd_stride");
    }
    require(*std::min_element(xyz.begin(),xyz.end())>=0 && size_t(in.tellg())+size_t(count)*stride==fs::file_size(path),"pcd_size");
    auto payload=in.tellg();
    std::ofstream out;
    if(!dest.empty()){
        out.open(dest,std::ios::binary);
        for(auto& h:header) out<<((h.first=="POINTS" || h.first=="WIDTH")?
            h.first+" "+std::to_string(count+extra.rows()):h.second)<<"\n";
    }
    auto outputPayload=dest.empty()?std::streampos(0):out.tellp();
    Cloud cloud(dest.empty()?count:0,3);
    std::vector<char> block(4096*stride);
    for(int i=0;i<count;i+=4096){
        int rows=std::min(count-i,4096);
        require(bool(in.read(block.data(),rows*stride)),"pcd_read");
        if(!dest.empty()) out.write(block.data(),rows*stride);
        else for(int j=0;j<rows;++j) for(int d=0;d<3;++d){
            float v;
            std::memcpy(&v,block.data()+j*stride+xyz[d],4);
            cloud(i+j,d)=v;
        }
    }
    require(cloud.allFinite() && extra.allFinite(),"invalid_pcd");
    if(!dest.empty()){
        std::fill(block.begin(),block.end(),0);
        for(int i=0;i<extra.rows();++i){
            for(int d=0;d<3;++d) std::memcpy(block.data()+xyz[d],&extra(i,d),4);
            out.write(block.data(),stride);
        }
        out.close();
        require(out.good(),"pcd_write");
        syncPath(dest);
        // Verify the on-disk row prefix before declaring a fixed-frame candidate.
        std::ifstream saved(dest,std::ios::binary);
        saved.seekg(outputPayload);
        in.seekg(payload);
        std::vector<char> check(block.size());
        for(int i=0;i<count;i+=4096){
            int n=std::min(count-i,4096)*stride;
            require(in.read(block.data(),n) && saved.read(check.data(),n) &&
                    std::memcmp(block.data(),check.data(),n)==0,"parent_rows_changed");
        }
        require(size_t(outputPayload)+size_t(count+extra.rows())*stride==fs::file_size(dest),"pcd_size");
    }
    return cloud;
}
}  // namespace expansion
