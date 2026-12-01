use anyangle::algo::diagonal_taxicab as alg_dgtc;

use std::process::exit;

type Scalar = i64;

fn parse_grid_point(inp: &str) -> [Scalar; 2] {
    let parts = inp.split(',');
    if parts.len() != 2 {
        eprintln!("ERROR: grid point {:?} does not follow expected format \"X,Y\"", inp);
        exit(1);
    }

    [
        parts[0].parse().expect("integer"),
        parts[1].parse().expect("integer"),
    ]
}

fn main() {
    use clap::{ArgAction, Command, arg, command, value_parser};

    let matches = command!()
        .arg(arg!(FROM "grid point to start from").required(true))
        .arg(arg!(TO "grid point to end at").required(true))
        .get_matches();

    let start_point = parse_grid_point(&matches.get_one::<String>("FROM").unwrap());
    let end_point = parse_grid_point(&matches.get_one::<String>("TO").unwrap());

    let min_x = core::cmp::min(start_point[0], end_point[0]);
    let min_y = core::cmp::min(start_point[1], end_point[1]);
    let max_x = core::cmp::max(start_point[0], end_point[0]);
    let max_y = core::cmp::max(start_point[1], end_point[1]);
    let min = [min_x, min_y];
    let max = [max_x, max_y];

    let steps = alg_dgtc::render_step(
        
    );

    println!("Hello, world!");
}
