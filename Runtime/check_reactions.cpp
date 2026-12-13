// Offline Swift/C99 reaction and C++17 release parity, including malformed files.
#include "nskin_release.hpp"
#include <algorithm>
#include <array>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

struct Expected {
    int handle;
    uint32_t vertex;
    float load, force[3], displacement[3], position[3];
};

int main(int argc,char** argv) {
    if (argc!=3) {
        std::cerr << "usage: check-reactions arm.nskinmodel parity.csv\n";
        return 2;
    }
    std::ifstream input(argv[1],std::ios::binary),text(argv[2]);
    std::vector<unsigned char> data((std::istreambuf_iterator<char>(input)),{});
    nskin_model model{};
    if (!nskin_open(&model,data.data(),data.size()) || !model.modes || !text) return 3;
    nskin_model test{};
    const size_t offset=size_t(model.modes-data.data());
    if (nskin_open(&test,data.data(),data.size()-1)) return 4;
    auto invalid=data;
    invalid.push_back(0);
    if (nskin_open(&test,invalid.data(),invalid.size())) return 5;
    for (size_t j=offset-16;j<data.size();j+=4) {
        invalid=data;
        float nan=std::numeric_limits<float>::quiet_NaN();
        std::memcpy(invalid.data()+j,&nan,4);
        if (nskin_open(&test,invalid.data(),invalid.size())) return 6;
    }
    invalid=data;
    invalid[4]=3;
    if (nskin_open(&test,invalid.data(),invalid.size()) ||
        !nskin_open(&test,invalid.data(),offset-16) || test.modes ||
        nskin_contacts_apply_forces(&test,nullptr,0,0,nullptr,nullptr,nullptr)) return 7;
    nskin_response response{};
    if (nskin_handle_response(&test,0,&response) ||
        nskin_handle_response(&model,model.handles,&response) ||
        nskin_handle_response(&model,0,nullptr)) return 16;
    for (uint32_t id=0;id<model.handles;id++) {
        if (!nskin_handle_response(&model,id,&response) || !(response.meters_per_newton>0)) return 17;
        nskin::release_sample sample{};
        if (!nskin::release_at(response.frequency_hz,response.damping_ratio,0,sample) ||
            sample.gain!=1 || sample.velocity_per_second!=0) return 18;
    }
    const size_t count=3u*model.count;
    std::vector<float> held(count),tail(count),xyz(count);
    unsigned contacts=0,merged=0,rejected=0;
    double peakForce=0,peakDisplacement=0,peakPosition=0;
    std::string line;
    if (!std::getline(text,line)) return 8;
    for (unsigned frame=0;frame<96;++frame) {
        unsigned n=1+frame%8;
        nskin_contact c[8]{};
        nskin_reaction result[8]{};
        nskin_contact_stats stats{};
        double elapsed[8]{};
        Expected samples[8]{};
        float angle=0,weights[48];
        for (unsigned i=0;i<n;++i) {
            if (!std::getline(text,line)) return 9;
            std::replace(line.begin(),line.end(),',',' ');
            std::istringstream row(line);
            auto& e=samples[i];
            int src;
            unsigned f,items;
            float a;
            if (!(row>>f>>items>>a>>src>>c[i].depth>>elapsed[i]>>e.handle>>e.load) ||
                f!=frame || n!=items || (i && angle!=a) || src < -1 || src>=int(model.handles)) return 10;
            for (auto* column : {e.force,e.displacement,e.position}) {
                for (unsigned k=0;k<3;k++) if (!(row>>column[k]) || !std::isfinite(column[k])) return 11;
            }
            angle=a;
            const auto* handle=model.handle+16*std::max(src,0);
            e.vertex=nskin_u32(handle);
            if (src<0) std::memcpy(c[i].position,model.pivot,12);
            else std::memcpy(c[i].position,model.rest+16*e.vertex,12);
            std::memcpy(c[i].normal,handle+4,12);
        }
        if (!nskin_contacts_apply_forces(&model,c,n,angle,held.data(),&stats,result) ||
            !nskin::release_contacts(model,result,elapsed,n,tail.data(),count) ||
            !nskin_weights(&model,angle,weights) ||
            !nskin_apply_dented(&model,angle,weights,tail.data(),xyz.data())) return 12;
        merged+=stats.merged;
        rejected+=stats.rejected;
        for (unsigned i=0;i<n;++i) {
            const auto& e=samples[i];
            if (result[i].handle!=e.handle || !std::isfinite(e.load) || result[i].newtons<0) return 13;
            peakForce=std::max(peakForce,std::abs(double(e.load)-result[i].newtons));
            for (unsigned k=0;k<3;k++) {
                unsigned j=3*e.vertex+k;
                peakForce=std::max(peakForce,std::abs(double(e.force[k])-result[i].posed_newtons[k]));
                peakDisplacement=std::max(peakDisplacement,std::abs(double(e.displacement[k])-held[j]));
                peakPosition=std::max(peakPosition,std::abs(double(e.position[k])-xyz[j]));
            }
            ++contacts;
        }
        elapsed[0]=-1;
        if (nskin::release_contacts(model,result,elapsed,n,tail.data(),count) ||
            nskin_contacts_apply_forces(&model,c,9,angle,nullptr,&stats,result)) return 14;
    }
    if (text.peek()!=EOF || !rejected || !merged) return 15;
    std::cout<<"96 poses, "<<contacts<<" contacts ("<<merged<<" merged, "<<rejected
             <<" rejected). Peak Swift/runtime deltas: "<<peakForce<<" N, "
             <<peakDisplacement<<" m held, "<<peakPosition<<" m released.\n";
    return (peakForce>0.001 || peakDisplacement>1e-5 || peakPosition>1e-5);
}
