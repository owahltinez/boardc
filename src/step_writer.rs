use std::collections::BTreeMap;
use std::fmt::{self, Write as _};

fn fmt_prec(v: f64, decimals: usize, zero_eps: f64) -> String {
    let val = if v.abs() < zero_eps { 0.0 } else { v };
    let raw = format!("{val:.decimals$}");
    let trimmed = raw.trim_end_matches('0');
    if trimmed == "-0." {
        "0.".into()
    } else {
        trimmed.into()
    }
}

pub(crate) fn fmt_real(v: f64) -> String {
    fmt_prec(v, 6, 0.0)
}

pub(crate) fn fmt_dir(v: f64) -> String {
    fmt_prec(v, 15, 1e-15)
}

pub(crate) fn escape_step_str(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        let c = if (' '..='~').contains(&ch) { ch } else { '_' };
        match c {
            '\\' => out.push_str("\\\\"),
            '\'' => out.push_str("''"),
            _ => out.push(c),
        }
    }
    out
}

pub(crate) fn fmt_refs(ids: &[u32]) -> String {
    let mut out = String::with_capacity(ids.len() * 6);
    for (i, id) in ids.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        let _ = write!(out, "#{id}");
    }
    out
}

pub(crate) struct StepWriter {
    next_id: u32,
    body: String,
    styles: BTreeMap<[u64; 3], u32>,
    styled_items: Vec<u32>,
}

impl StepWriter {
    fn new() -> Self {
        Self {
            next_id: 1,
            body: String::with_capacity(16_384),
            styles: BTreeMap::new(),
            styled_items: Vec::new(),
        }
    }

    pub(crate) fn add(&mut self, entity: &str) -> u32 {
        self.add_fmt(format_args!("{entity}"))
    }

    pub(crate) fn add_fmt(&mut self, args: fmt::Arguments<'_>) -> u32 {
        let id = self.next_id;
        self.next_id += 1;
        let _ = write!(self.body, "#{id}=");
        let _ = self.body.write_fmt(args);
        self.body.push_str(";\n");
        id
    }

    pub(crate) fn pt(&mut self, x: f64, y: f64, z: f64) -> u32 {
        self.add_fmt(format_args!(
            "CARTESIAN_POINT('',({},{},{}))",
            fmt_real(x),
            fmt_real(y),
            fmt_real(z)
        ))
    }

    pub(crate) fn dir(&mut self, x: f64, y: f64, z: f64) -> u32 {
        let len = (x * x + y * y + z * z).sqrt();
        let (ux, uy, uz) = if len > 0.0 {
            (x / len, y / len, z / len)
        } else {
            (0.0, 0.0, 1.0)
        };
        self.add_fmt(format_args!(
            "DIRECTION('',({},{},{}))",
            fmt_dir(ux),
            fmt_dir(uy),
            fmt_dir(uz)
        ))
    }

    pub(crate) fn axis2(&mut self, orig: [f64; 3], axis: [f64; 3], ref_dir: [f64; 3]) -> u32 {
        let p = self.pt(orig[0], orig[1], orig[2]);
        let a = self.dir(axis[0], axis[1], axis[2]);
        let r = self.dir(ref_dir[0], ref_dir[1], ref_dir[2]);
        self.add_fmt(format_args!("AXIS2_PLACEMENT_3D('',#{p},#{a},#{r})"))
    }

    pub(crate) fn plane(&mut self, orig: [f64; 3], axis: [f64; 3], ref_dir: [f64; 3]) -> u32 {
        let ax = self.axis2(orig, axis, ref_dir);
        self.add_fmt(format_args!("PLANE('',#{ax})"))
    }

    pub(crate) fn vertex(&mut self, x: f64, y: f64, z: f64) -> u32 {
        let p = self.pt(x, y, z);
        self.add_fmt(format_args!("VERTEX_POINT('',#{p})"))
    }

    pub(crate) fn line_edge(&mut self, v0: u32, v1: u32, p0: [f64; 3], p1: [f64; 3]) -> u32 {
        let p = self.pt(p0[0], p0[1], p0[2]);
        let d = self.dir(p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]);
        let v = self.add_fmt(format_args!("VECTOR('',#{d},1.)"));
        let line = self.add_fmt(format_args!("LINE('',#{p},#{v})"));
        self.add_fmt(format_args!("EDGE_CURVE('',#{v0},#{v1},#{line},.T.)"))
    }

    pub(crate) fn circle_edge(&mut self, v0: u32, v1: u32, circle: u32) -> u32 {
        self.add_fmt(format_args!("EDGE_CURVE('',#{v0},#{v1},#{circle},.T.)"))
    }

    pub(crate) fn edge_loop(&mut self, oriented: &[(u32, bool)]) -> u32 {
        let ids: Vec<u32> = oriented
            .iter()
            .map(|&(ec, sense)| {
                let s = if sense { ".T." } else { ".F." };
                self.add_fmt(format_args!("ORIENTED_EDGE('',*,*,#{ec},{s})"))
            })
            .collect();
        self.add_fmt(format_args!("EDGE_LOOP('',({}))", fmt_refs(&ids)))
    }

    pub(crate) fn planar_face(
        &mut self,
        surf: u32,
        outer: &[(u32, bool)],
        inners: &[Vec<(u32, bool)>],
    ) -> u32 {
        let ol = self.edge_loop(outer);
        let mut bounds = Vec::with_capacity(1 + inners.len());
        bounds.push(self.add_fmt(format_args!("FACE_OUTER_BOUND('',#{ol},.T.)")));
        for il in inners {
            let lid = self.edge_loop(il);
            bounds.push(self.add_fmt(format_args!("FACE_BOUND('',#{lid},.T.)")));
        }
        self.add_fmt(format_args!(
            "ADVANCED_FACE('',({}),#{surf},.T.)",
            fmt_refs(&bounds)
        ))
    }

    pub(crate) fn quad_face(
        &mut self,
        surf: u32,
        same_sense: bool,
        edges: [(u32, bool); 4],
    ) -> u32 {
        let lid = self.edge_loop(&edges);
        let fb = self.add_fmt(format_args!("FACE_OUTER_BOUND('',#{lid},.T.)"));
        let ss = if same_sense { ".T." } else { ".F." };
        self.add_fmt(format_args!("ADVANCED_FACE('',(#{fb}),#{surf},{ss})"))
    }

    pub(crate) fn closed_shell_solid(&mut self, name: &str, faces: &[u32]) -> u32 {
        let shell = self.add_fmt(format_args!("CLOSED_SHELL('',({}))", fmt_refs(faces)));
        self.add_fmt(format_args!(
            "MANIFOLD_SOLID_BREP('{}',#{shell})",
            escape_step_str(name)
        ))
    }

    pub(crate) fn style_solid(&mut self, solid_id: u32, rgb: [f64; 3]) {
        let c = rgb.map(|x| {
            let v = x.clamp(0.0, 1.0);
            if v == 0.0 { 0.0 } else { v }
        });
        let key = c.map(f64::to_bits);
        let psa = if let Some(&id) = self.styles.get(&key) {
            id
        } else {
            let col = self.add_fmt(format_args!(
                "COLOUR_RGB('',{},{},{})",
                fmt_real(c[0]),
                fmt_real(c[1]),
                fmt_real(c[2])
            ));
            let fill = self.add_fmt(format_args!("FILL_AREA_STYLE_COLOUR('',#{col})"));
            let fas = self.add_fmt(format_args!("FILL_AREA_STYLE('',(#{fill}))"));
            let sfa = self.add_fmt(format_args!("SURFACE_STYLE_FILL_AREA(#{fas})"));
            let sss = self.add_fmt(format_args!("SURFACE_SIDE_STYLE('',(#{sfa}))"));
            let ssu = self.add_fmt(format_args!("SURFACE_STYLE_USAGE(.BOTH.,#{sss})"));
            let id = self.add_fmt(format_args!("PRESENTATION_STYLE_ASSIGNMENT((#{ssu}))"));
            self.styles.insert(key, id);
            id
        };
        let si = self.add_fmt(format_args!("STYLED_ITEM('color',(#{psa}),#{solid_id})"));
        self.styled_items.push(si);
    }
}

pub(crate) struct StepAssembly {
    pub writer: StepWriter,
    root_name: String,
    pc: u32,
    pdc: u32,
    ctx: u32,
    world_axis: u32,
    root_pd: u32,
    root_sr: u32,
    all_prods: Vec<u32>,
}

fn register_part_rep(w: &mut StepWriter, esc: &str, pc: u32, pdc: u32, rep: u32) -> (u32, u32) {
    let prod = w.add_fmt(format_args!("PRODUCT('{esc}','{esc}','',(#{pc}))"));
    let pdf = w.add_fmt(format_args!("PRODUCT_DEFINITION_FORMATION('','',#{prod})"));
    let pd = w.add_fmt(format_args!(
        "PRODUCT_DEFINITION('design','',#{pdf},#{pdc})"
    ));
    let pds = w.add_fmt(format_args!("PRODUCT_DEFINITION_SHAPE('','',#{pd})"));
    w.add_fmt(format_args!(
        "SHAPE_DEFINITION_REPRESENTATION(#{pds},#{rep})"
    ));
    (prod, pd)
}

impl StepAssembly {
    pub(crate) fn new(root_name: &str) -> Self {
        let mut w = StepWriter::new();
        let esc = escape_step_str(root_name);
        let ac = w.add("APPLICATION_CONTEXT('automotive design')");
        w.add_fmt(format_args!(
            "APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#{ac})"
        ));
        let pc = w.add_fmt(format_args!("PRODUCT_CONTEXT('',#{ac},'mechanical')"));
        let pdc = w.add_fmt(format_args!(
            "PRODUCT_DEFINITION_CONTEXT('part definition',#{ac},'design')"
        ));
        let u_len = w.add("( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) )");
        let u_ang = w.add("( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) )");
        let u_sr = w.add("( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() )");
        let unc = w.add_fmt(format_args!(
            "UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-06),#{u_len},'distance_accuracy_value','confusion accuracy')"
        ));
        let ctx = w.add_fmt(format_args!(
            "( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{unc})) GLOBAL_UNIT_ASSIGNED_CONTEXT((#{u_len},#{u_ang},#{u_sr})) REPRESENTATION_CONTEXT('Context #1','3D Context with UNIT and UNCERTAINTY') )"
        ));
        let world_axis = w.axis2([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
        let root_sr = w.add_fmt(format_args!(
            "SHAPE_REPRESENTATION('',(#{world_axis}),#{ctx})"
        ));
        let (root_prod, root_pd) = register_part_rep(&mut w, &esc, pc, pdc, root_sr);
        Self {
            writer: w,
            root_name: esc,
            pc,
            pdc,
            ctx,
            world_axis,
            root_pd,
            root_sr,
            all_prods: vec![root_prod],
        }
    }

    pub(crate) fn add_part(&mut self, part_name: &str, solids: &[u32]) {
        if solids.is_empty() {
            return;
        }
        let esc = escape_step_str(part_name);
        let mut items = Vec::with_capacity(solids.len() + 1);
        items.extend_from_slice(solids);
        items.push(self.world_axis);
        let rep = self.writer.add_fmt(format_args!(
            "ADVANCED_BREP_SHAPE_REPRESENTATION('{esc}',({}),#{})",
            fmt_refs(&items),
            self.ctx
        ));
        let (prod, pd) = register_part_rep(&mut self.writer, &esc, self.pc, self.pdc, rep);
        let idt = self.writer.add_fmt(format_args!(
            "ITEM_DEFINED_TRANSFORMATION('','',#{},#{})",
            self.world_axis, self.world_axis
        ));
        let srr = self.writer.add_fmt(format_args!(
            "( REPRESENTATION_RELATIONSHIP('','',#{rep},#{}) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#{idt}) SHAPE_REPRESENTATION_RELATIONSHIP() )",
            self.root_sr
        ));
        let nauo = self.writer.add_fmt(format_args!(
            "NEXT_ASSEMBLY_USAGE_OCCURRENCE('{esc}','{esc}','',#{},#{pd},$)",
            self.root_pd
        ));
        let nauo_pds = self
            .writer
            .add_fmt(format_args!("PRODUCT_DEFINITION_SHAPE('','',#{nauo})"));
        self.writer.add_fmt(format_args!(
            "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#{srr},#{nauo_pds})"
        ));
        self.all_prods.push(prod);
    }

    pub(crate) fn finish(mut self) -> String {
        if !self.writer.styled_items.is_empty() {
            let refs = fmt_refs(&self.writer.styled_items);
            self.writer.add_fmt(format_args!(
                "MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',({refs}),#{})",
                self.ctx
            ));
        }
        let pregs = fmt_refs(&self.all_prods);
        self.writer.add_fmt(format_args!(
            "PRODUCT_RELATED_PRODUCT_CATEGORY('part',$,({pregs}))"
        ));
        let mut out = String::with_capacity(self.writer.body.len() + 512);
        out.push_str(
            "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('boardc PCB 3D STEP model'),'2;1');\n",
        );
        let _ = writeln!(
            out,
            "FILE_NAME('{}.step','2026-01-01T00:00:00',('boardc'),('boardc'),'boardc','boardc','');",
            self.root_name
        );
        out.push_str(
            "FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));\nENDSEC;\nDATA;\n",
        );
        out.push_str(&self.writer.body);
        out.push_str("ENDSEC;\nEND-ISO-10303-21;\n");
        out
    }
}
