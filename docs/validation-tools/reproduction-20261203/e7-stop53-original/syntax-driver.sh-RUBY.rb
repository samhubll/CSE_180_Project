require 'json';p=ARGV[0];x=File.read('/proc/'+p+'/stat').split(') ',2).last.split;File.write(ARGV[1],JSON.generate({pid:p.to_i,start_ticks:x[19]})+"\n")
