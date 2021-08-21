use clap::Parser;
use wd_cli::{dispatch, WindwardCli};

fn main() {
    let cli = WindwardCli::parse();
    if let Err(err) = dispatch(cli) {
        eprintln!("windward error: {}", err);
        std::process::exit(1);
    }
}
