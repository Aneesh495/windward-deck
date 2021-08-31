//! Airport taxiway centerline graph connecting parking stands to hold-short points and runway thresholds.

use crate::airports::AirportSpec;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TaxiNode {
    pub id: String,
    pub north_m: f64,
    pub east_m: f64,
    pub is_hold_short: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TaxiEdge {
    pub name: String,
    pub from_id: String,
    pub to_id: String,
    pub length_m: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TaxiNetwork {
    pub airport_icao: String,
    pub nodes: Vec<TaxiNode>,
    pub edges: Vec<TaxiEdge>,
}

impl TaxiNetwork {
    pub fn build_for_airport(ap: &AirportSpec) -> Self {
        let mut nodes = Vec::new();
        let mut edges = Vec::new();
        let rwy = ap.primary_runway();
        let hdg = rwy.end_a.heading_true_deg.to_radians();
        let dn = hdg.cos();
        let de = hdg.sin();
        let rn = -de;
        let re = dn;

        let thr_a = TaxiNode {
            id: format!("RWY_{}_THR", rwy.end_a.designator),
            north_m: rwy.end_a.threshold_north_m,
            east_m: rwy.end_a.threshold_east_m,
            is_hold_short: false,
        };
        let hold_a = TaxiNode {
            id: format!("HS_{}", rwy.end_a.designator),
            north_m: rwy.end_a.threshold_north_m + rn * (rwy.width_m * 0.5 + 32.0),
            east_m: rwy.end_a.threshold_east_m + re * (rwy.width_m * 0.5 + 32.0),
            is_hold_short: true,
        };
        let mid_twy = TaxiNode {
            id: "TWY_A_MID".into(),
            north_m: 0.5 * (rwy.end_a.threshold_north_m + rwy.end_b.threshold_north_m) + rn * 95.0,
            east_m: 0.5 * (rwy.end_a.threshold_east_m + rwy.end_b.threshold_east_m) + re * 95.0,
            is_hold_short: false,
        };

        nodes.push(thr_a.clone());
        nodes.push(hold_a.clone());
        nodes.push(mid_twy.clone());
        link_bidir(&mut edges, "A1", &thr_a, &hold_a);
        link_bidir(&mut edges, "A", &hold_a, &mid_twy);

        for (i, stand) in ap.parking_stands.iter().enumerate() {
            let s_node = TaxiNode {
                id: format!("STAND_{}", i),
                north_m: stand.north_m,
                east_m: stand.east_m,
                is_hold_short: false,
            };
            link_bidir(&mut edges, &format!("APRON_{}", i), &s_node, &mid_twy);
            nodes.push(s_node);
        }

        Self {
            airport_icao: ap.icao.clone(),
            nodes,
            edges,
        }
    }

    pub fn shortest_route(&self, from_id: &str, to_id: &str) -> Option<(Vec<TaxiNode>, f64)> {
        let idx_map: std::collections::HashMap<&str, usize> = self
            .nodes
            .iter()
            .enumerate()
            .map(|(i, n)| (n.id.as_str(), i))
            .collect();
        let start = *idx_map.get(from_id)?;
        let goal = *idx_map.get(to_id)?;
        let n = self.nodes.len();
        let mut dist = vec![f64::INFINITY; n];
        let mut prev = vec![None::<usize>; n];
        let mut visited = vec![false; n];
        dist[start] = 0.0;

        for _ in 0..n {
            let mut u = None;
            let mut best = f64::INFINITY;
            for i in 0..n {
                if !visited[i] && dist[i] < best {
                    best = dist[i];
                    u = Some(i);
                }
            }
            let Some(u) = u else { break };
            if u == goal {
                break;
            }
            visited[u] = true;
            let u_id = &self.nodes[u].id;
            for e in self.edges.iter().filter(|e| &e.from_id == u_id) {
                if let Some(&v) = idx_map.get(e.to_id.as_str()) {
                    let alt = dist[u] + e.length_m;
                    if alt < dist[v] {
                        dist[v] = alt;
                        prev[v] = Some(u);
                    }
                }
            }
        }
        if !dist[goal].is_finite() {
            return None;
        }
        let mut path = Vec::new();
        let mut cur = Some(goal);
        while let Some(c) = cur {
            path.push(self.nodes[c].clone());
            cur = prev[c];
        }
        path.reverse();
        Some((path, dist[goal]))
    }
}

fn link_bidir(edges: &mut Vec<TaxiEdge>, name: &str, a: &TaxiNode, b: &TaxiNode) {
    let len = (a.north_m - b.north_m).hypot(a.east_m - b.east_m);
    edges.push(TaxiEdge {
        name: name.into(),
        from_id: a.id.clone(),
        to_id: b.id.clone(),
        length_m: len,
    });
    edges.push(TaxiEdge {
        name: name.into(),
        from_id: b.id.clone(),
        to_id: a.id.clone(),
        length_m: len,
    });
}
