# run5-crawl.service: the run5_crawl controller with its own log file per start
cd /opt/booster/Gait/custom/run5_deploy
mkdir -p logs
exec ./run_run5_crawl_hw.sh >> logs/crawl_controller_$(date +%Y%m%d_%H%M%S).log 2>&1
