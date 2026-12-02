# Offline-only SQLite/CDR readers, shared with the F4 bag inspector.
# Loading defines readers only; no ROS APIs or message publication.
# Offline-only inspection of real saved C++ collector JSON, search logs and
# SQLite rosbag CDR bytes. No ROS/Gazebo API or message publication.
require 'json'; require 'yaml'; require 'digest'; require 'fiddle/import'; require 'time'
module Sqlite
 extend Fiddle::Importer
 dlload 'libsqlite3.so.0'
 extern 'int sqlite3_open_v2(const char*, void*, int, const char*)'
 extern 'int sqlite3_close(void*)'
 extern 'int sqlite3_prepare_v2(void*, const char*, int, void*, void*)'
 extern 'int sqlite3_step(void*)'
 extern 'int sqlite3_finalize(void*)'
 extern 'long long sqlite3_column_int64(void*, int)'
 extern 'void* sqlite3_column_text(void*, int)'
 extern 'void* sqlite3_column_blob(void*, int)'
 extern 'int sqlite3_column_bytes(void*, int)'
end
def pointer_slot; Fiddle::Pointer.malloc(Fiddle::SIZEOF_VOIDP).tap{|p|p[0,Fiddle::SIZEOF_VOIDP]=[0].pack('J')};end
def load_pointer(slot);Fiddle::Pointer.new(slot[0,Fiddle::SIZEOF_VOIDP].unpack1('J'));end
class Database
 def initialize(path)
  out=pointer_slot;raise 'Could not open readonly bag database' unless Sqlite.sqlite3_open_v2(path,out,1,nil)==0;@db=load_pointer(out)
 end
 def each(sql)
  out=pointer_slot;raise 'SQLite prepare failed' unless Sqlite.sqlite3_prepare_v2(@db,sql,-1,out,nil)==0;statement=load_pointer(out)
  begin
   loop do
    rc=Sqlite.sqlite3_step(statement);break if rc==101;raise "SQLite step failed #{rc}" unless rc==100;yield statement
   end
  ensure;Sqlite.sqlite3_finalize(statement);end
 end
 def close;Sqlite.sqlite3_close(@db);end
end
def text_col(s,i);p=Sqlite.sqlite3_column_text(s,i);p.to_i.zero? ? '' : p.to_s;end
def blob_col(s,i);n=Sqlite.sqlite3_column_bytes(s,i);p=Sqlite.sqlite3_column_blob(s,i);p.to_s(n);end
class Cdr
 def initialize(bytes)
  raise 'Unsupported CDR encapsulation' unless bytes.bytesize>=4&&bytes.getbyte(0)==0&&[0,1].include?(bytes.getbyte(1));@bytes=bytes;@little=bytes.getbyte(1)==1;@at=4
 end
 def align(n);@at+=(-( @at-4))%n;end
 def take(n);v=@bytes.byteslice(@at,n);raise 'Truncated CDR' unless v&&v.bytesize==n;@at+=n;v;end
 def u32;align(4);take(4).unpack1(@little ? 'L<' : 'L>');end
 def i32;align(4);take(4).unpack1(@little ? 'l<' : 'l>');end
 def double;align(8);take(8).unpack1(@little ? 'E' : 'G');end
 def string;n=u32;raise 'Bad CDR string size' unless n.between?(1,1048576);s=take(n);raise 'Unterminated CDR string' unless s.getbyte(n-1)==0;s.byteslice(0,n-1);end
 def header
  sec=i32;ns=u32;raise 'Malformed source stamp' unless ns<1000000000;{source_ns:sec*1000000000+ns,frame:string}
 end
 def transform
  h=header;h[:child]=string;h[:translation]=3.times.map{double};h[:quaternion]=4.times.map{double};raise 'Nonfinite TF' unless (h[:translation]+h[:quaternion]).all?(&:finite?);raise 'Nonunit TF quaternion' unless (h[:quaternion].sum{|q|q*q}-1).abs<=0.001;h
 end
 def odometry
  h=header;h[:child]=string;7.times{double};36.times{double};v=6.times.map{double};36.times{double};raise 'Nonfinite odometry' unless v.all?(&:finite?);h[:linear_speed]=Math.hypot(v[0],v[1]);h[:angular_speed]=v[5].abs;h
 end
end
