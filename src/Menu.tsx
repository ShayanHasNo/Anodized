import { useEffect, useRef, useState } from 'react';

/**
 * A button that opens a small panel beneath it.
 *
 * Closes on an outside click or Escape. Children receive `close` so a menu
 * item can dismiss the panel after acting, while a panel holding form fields
 * (the run settings) can simply ignore it and stay open.
 */
export function Menu({
  label, title, wide, quiet, children,
}: {
  label: React.ReactNode;
  title?: string;
  wide?: boolean;
  quiet?: boolean;
  children: (close: () => void) => React.ReactNode;
}) {
  const [open, setOpen] = useState(false);
  const ref = useRef<HTMLDivElement>(null);

  useEffect(() => {
    if (!open) return;
    const onDown = (e: MouseEvent) => {
      if (ref.current && !ref.current.contains(e.target as Node)) setOpen(false);
    };
    const onKey = (e: KeyboardEvent) => { if (e.key === 'Escape') setOpen(false); };
    window.addEventListener('mousedown', onDown);
    window.addEventListener('keydown', onKey);
    return () => {
      window.removeEventListener('mousedown', onDown);
      window.removeEventListener('keydown', onKey);
    };
  }, [open]);

  return (
    <div className="menu" ref={ref}>
      <button className={`btn${quiet ? ' quiet' : ''}`} title={title}
        aria-haspopup="true" aria-expanded={open}
        onClick={() => setOpen((v) => !v)}>
        {label}<span className="caret" aria-hidden="true">▾</span>
      </button>
      {open && (
        <div className={`menu-pop${wide ? ' wide' : ''}`} role="menu">
          {children(() => setOpen(false))}
        </div>
      )}
    </div>
  );
}
