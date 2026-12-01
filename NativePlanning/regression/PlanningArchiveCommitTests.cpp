#include "PlanningArchiveCommit.h"
#include <QFile>
#include <QJsonDocument>
#include <QTemporaryDir>
#include <atomic>
#include <fstream>
#include <iostream>

static void require(bool value,const char* message) {if(!value)throw std::runtime_error(message);}
static void put(const std::filesystem::path& path,const char* value) {std::ofstream(path)<<value;}
static std::string read(const std::filesystem::path& path) {std::ifstream in(path);return {std::istreambuf_iterator<char>(in),{}};}
int main(int argc,char** argv) {try {
    QTemporaryDir directory;require(directory.isValid(),"Temporary directory unavailable");
    const auto root=std::filesystem::path(directory.path().toStdWString());
    const auto archive=root/"free.oringe.txt",pending=root/"free.oringe.tmp";
    put(archive,"old");put(pending,"new");
#ifdef _WIN32
    // Reproduce the actual consumer's QFile handle, without starting any GUI.
    QFile reader(QString::fromStdWString(archive.wstring()));
    require(reader.open(QIODevice::ReadOnly),"Cannot open archive consumer");
    require(!MoveFileExW(pending.c_str(),archive.c_str(),MOVEFILE_REPLACE_EXISTING|MOVEFILE_WRITE_THROUGH),
        "Legacy replacement should reproduce the QFile sharing failure");
    const auto legacyError=GetLastError();
    require(legacyError==ERROR_SHARING_VIOLATION || legacyError==ERROR_ACCESS_DENIED,
        "Expected Windows sharing error from actual QFile reader");
    std::cout<<"Reproduced legacy commit failure: Win32 "<<legacyError<<'\n';
    std::atomic<bool> entered{false};unsigned attempts=0;std::exception_ptr failure;
    std::thread writer([&] {
        try {attempts=rws_native_planning::detail::commitPlanningArchive(pending,archive,[&]{entered=true;return false;});}
        catch(...) {failure=std::current_exception();}
    });
    while(!entered)std::this_thread::yield();
    std::this_thread::sleep_for(std::chrono::milliseconds(120));
    const auto bytes=reader.readAll();reader.close(); // Production read/close order.
    writer.join();if(failure)std::rethrow_exception(failure);
    require(bytes=="old" && read(archive)=="new" && attempts>1 && !std::filesystem::exists(pending),
        "Transient reader must preserve old bytes and allow atomic replacement after release");
    put(pending,"next");require(reader.open(QIODevice::ReadOnly),"Cannot reopen consumer");
    bool failedClosed=false;
    try {rws_native_planning::detail::commitPlanningArchive(pending,archive,{},std::chrono::milliseconds(100));}
    catch(const std::exception& e) {const std::string message=e.what();failedClosed=message.find("Win32 error")!=std::string::npos && message.find("free.oringe.txt")!=std::string::npos;}
    reader.close();
    require(failedClosed && read(archive)=="new" && read(pending)=="next",
        "Persistent lock must fail with path/error while preserving both files");
#else
    rws_native_planning::detail::commitPlanningArchive(pending,archive);
    require(read(archive)=="new","Atomic replacement failed");
#endif
    put(pending,"cancelled");bool stopped=false;
    try {rws_native_planning::detail::commitPlanningArchive(pending,archive,[]{return true;});}
    catch(const std::exception&) {stopped=true;}
    require(stopped && read(archive)=="new" && read(pending)=="cancelled","STOP must preserve saved archive and pending bytes");
    std::filesystem::remove(pending);bool missing=false;
    try {rws_native_planning::detail::commitPlanningArchive(pending,archive);}
    catch(const std::exception&) {missing=true;}
    require(missing && read(archive)=="new","Missing temporary file must not erase prior archive");
    if(argc>1) {
        const auto source=std::filesystem::u8path(argv[1]);
        std::filesystem::copy_file(source,archive,std::filesystem::copy_options::overwrite_existing);
        std::filesystem::copy_file(source,pending,std::filesystem::copy_options::overwrite_existing);
        QFile snapshot(QString::fromStdWString(archive.wstring()));
        require(snapshot.open(QIODevice::ReadOnly),"Cannot open production-size snapshot");
        std::exception_ptr error;
        std::thread writer([&] {try {rws_native_planning::detail::commitPlanningArchive(pending,archive);}catch(...) {error=std::current_exception();}});
        const auto bytes=snapshot.readAll();snapshot.close();
        // Parsing the actual large archive must not keep its read handle open.
        const auto parsed=QJsonDocument::fromJson(bytes);
        writer.join();if(error)std::rethrow_exception(error);
        require(parsed.isObject() && std::filesystem::file_size(archive)==std::filesystem::file_size(source),
            "Production-size candidate archive must remain complete JSON");
        std::cout<<"PASS production archive read/parse overlaps commit: "<<bytes.size()<<" bytes\n";
    }
    std::cout<<"PASS actual QFile contention, retry, bounded failure, cancellation and retained archives\n";return 0;
} catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}}
