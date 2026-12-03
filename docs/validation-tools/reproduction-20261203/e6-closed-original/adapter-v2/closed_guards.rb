require 'json';require 'yaml';require 'digest';require 'fileutils';require 'open3'
VARIANT='d4bbdd25ca1e8bac5ec983eccc5ee32079d4828b4faa554fa9d6c8aed5b55e80'
PARENT='9df914eff7fb3b392d304bee9d4e5b49290f95eeb15444d72a981e563c8bdb82'
def e7_pin(p);{path:File.expand_path(p),bytes:File.size(p),sha256:Digest::SHA256.file(p).hexdigest};end
def e7_closed!(run)
 raise 'Wrong closed E6 case' unless File.expand_path(run)=='/tmp/cse180-validation/20261203-depth10-E6-close-pair-02'
 output,status=Open3.capture2('ruby','/tmp/cse180-depth10-E6-close-pair02-closed-analysis-20261203/closed-guard.rb');raise 'Exact owner/token/FD closure failed' unless status.success?&&JSON.parse(output)['closed_guard_pass']
 h=JSON.parse(File.read(run+'/hold.json'));p=JSON.parse(File.read(run+'/protocol.json'));s=YAML.safe_load(File.read(run+'/search-parameters.yaml')).values.first.fetch('ros__parameters')
 raise 'Wrong D4/parent/runtime source' unless h['source_identity']==VARIANT&&h['production_parent_source_identity']==PARENT&&h['validation_only']==true&&h['acceptance_pass_claimed']==false&&p['variant_source_identity']==VARIANT&&p['production_parent_source_identity']==PARENT&&File.read(run+'/source-identity.txt').strip==PARENT&&File.read(run+'/variant-source-identity.txt').strip==VARIANT
 raise 'Wrong route/runtime limits' unless s['use_sim_time']==true&&s['max_depth_m']==10.0&&s['min_confidence']==0.5&&s['source_identity']==VARIANT&&s['smoke_start_index']==17&&s['smoke_waypoints']==1&&p['minimum_images_per_heading']==20&&p['minimum_dwell_sim_sec']==10&&p['settle_sim_sec']==0.5&&p['existing_headings']==8
 raise 'Raw recorder nonzero' unless File.read(run+'/recorder.exit').strip=='0'
 [h,VARIANT,JSON.parse(File.read(run+'/stopped-odom.json'))]
end
if $PROGRAM_NAME==__FILE__;h,id,s=e7_closed!(ARGV.fetch(0));puts JSON.generate({closed:true,variant:id,parent:PARENT,status:h['status'],SQL_opened:false});end
