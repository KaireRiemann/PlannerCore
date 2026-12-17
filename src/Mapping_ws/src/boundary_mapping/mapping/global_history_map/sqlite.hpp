#pragma once
#include "boundary_codec.hpp"
#include <sqlite3.h>
namespace history {
inline void check(sqlite3* db, int code) {
    if (code!=SQLITE_OK) throw std::runtime_error(sqlite3_errmsg(db));
}
inline void exec(sqlite3* db, const char* sql) {
    check(db,sqlite3_exec(db,sql,nullptr,nullptr,nullptr));
}
struct Tx {
    sqlite3* db;
    explicit Tx(sqlite3* p):db(p) { exec(db,"BEGIN IMMEDIATE"); }
    ~Tx() { if (db) sqlite3_exec(db,"ROLLBACK",nullptr,nullptr,nullptr); }
    void commit() { exec(db,"COMMIT"); db=nullptr; }
};
struct Query {
    sqlite3* db;
    sqlite3_stmt* s=nullptr;
    Query(sqlite3* p,const char* sql):db(p) {
        check(db,sqlite3_prepare_v2(db,sql,-1,&s,nullptr));
    }
    ~Query() { sqlite3_finalize(s); }
    Query(const Query&)=delete;
    void bind(int i,int64_t n) { check(db,sqlite3_bind_int64(s,i,n)); }
    void bind(int i,Index p) { for (int v:p) bind(i++,v); }
    void bind(int i,const Bytes& b) {
        check(db,sqlite3_bind_blob(s,i,b.data(),int(b.size()),SQLITE_TRANSIENT));
    }
    bool row() {
        int rc=sqlite3_step(s);
        if (rc==SQLITE_ROW) return true;
        if (rc!=SQLITE_DONE) throw std::runtime_error(sqlite3_errmsg(db));
        return false;
    }
    int num(int i) { return sqlite3_column_int(s,i); }
    Bytes bytes(int i) {
        auto b=static_cast<const uint8_t*>(sqlite3_column_blob(s,i));
        int n=sqlite3_column_bytes(s,i);
        if (!b || n<1) throw std::runtime_error("empty blob");
        return {b,b+n};
    }
};
} // namespace history
